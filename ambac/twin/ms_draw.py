"""Reach, grip, withdraw and point the surveyed backpack handle after a shield release.

The shoulder, elbow, wrist and two free bodies are integrated continuously.
At grasp, two kinematically coincident descriptions of one massive part
are exchanged at rest relative to one another. No velocity projection.
"""

import argparse
from dataclasses import asdict, dataclass
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline

from ..simulate import _CALLBACK_LOCK
from .build import urdf, write
from .common import D2R, fk
from .condition import assemble
from .controller import record_state
from .flight import PERIOD, Motor, norm
from .ms_armed import DURATION, SWING, Trial, check_event
from .ms_inputs import UNPACKED
from .ms_model import GRIP_PROFILE, RACK_PROFILE
from .ms_rush import OUT as RUSH
from .ms_rush import SIDE, Move, bias, fly, geometry, measure, release
from .ms_rush_plan import solve_trim
from .ms_rush_scores import crossing, samples
from .ms_saber import SEAT, SLIDE, grip, socket
from .ms_trim import FLIGHT
from .ms_vector import MainDrive, validate
from .payload import conserved, free_plate, update
from .slew import step

OUT = RUSH.parent / "draw"


@dataclass(frozen=True)
class Draw(Move):
    reach_s: float = 3.12
    pull_s: float = 1.00
    around_deg: float = 19.0

    def __post_init__(self):
        super().__post_init__()
        clocks = np.array([self.reach_s, self.pull_s]) / PERIOD
        if (
            self.retain
            or self.lift
            or not np.isfinite(self.around_deg)
            or not np.isfinite(clocks).all()
            or np.min(clocks) < 1
            or np.max(abs(clocks - clocks.round())) > 1e-8
        ):
            raise ValueError("The draw follows a throw and uses two positive control intervals")

    @property
    def grasp(self):
        return DURATION + self.reach_s

    @property
    def handoff(self):
        return self.grasp + self.pull_s


def candidate():
    return Draw("draw", 3.0, bias(42, 0.08), closed=SIDE)


def hardware(folder):
    folder.mkdir(parents=True, exist_ok=True)
    item = Trial()
    trio = tuple(
        assemble(name, right_hand=item.hand, left_shield_kg=shield, physical=True)
        for name, shield in ((RACK_PROFILE, item.shield_kg), (RACK_PROFILE, None), (GRIP_PROFILE, None))
    )
    first, rack, hand = trio
    loaded = first.vehicle("native")
    stowed = rack.vehicle("native")
    ready = hand.vehicle("native", blocked=FLIGHT["rx78"][2])
    plate = free_plate(first.plant.parts["fore_l"][-1], folder)
    drive = MainDrive(ready, validate(hand, {}))
    trim = solve_trim(hand, ready, drive)
    return trio, (loaded, stowed, ready, plate), drive, trim


def path(plant, q0, t, duration, *, swing=None):
    """One quintic phase with zero endpoint speed and acceleration."""
    u, v, a = step(np.clip(t / duration, 0.0, 1.0))
    v /= duration
    a /= duration**2
    if swing is not None:
        start = q0[:6]
        delta = grip(plant) - start
        bend = np.zeros(6)
        bend[2] = swing * D2R
        x = u[:, None]
        value = start + x * delta + 4 * x * (1.0 - x) * bend
        slope = delta + 4 * (1 - 2 * x) * bend
        second = -8 * bend
    else:
        grid = np.linspace(0, 1, 33)
        curve = CubicSpline(grid, [grip(plant, SEAT + SLIDE * s) for s in grid])
        value, slope, second = [curve(u, j) for j in (0, 1, 2)]
    q = np.tile(q0, (len(t), 1))
    dq = np.zeros_like(q)
    ddq = np.zeros_like(q)
    q[:, :6] = value
    dq[:, :6] = slope * v[:, None]
    ddq[:, :6] = second * v[:, None] ** 2 + slope * a[:, None]
    return SimpleNamespace(q=q, dq=dq, ddq=ddq)


def splice(model, data, initial):
    """Require equality at a topology change without patching the state."""
    P = conserved(model, data)
    prior = initial["momentum"][-1]
    com = initial["com"][-1]
    return dict(
        linear_Ns=norm(P[:3] - prior[:3]),
        angular_Nms=norm(P[3:6] - prior[3:6]),
        energy_J=abs(P[6] - prior[6]),
        com_m=norm(data.subtree_com[1] - com),
    )


def follow(rig, plate, z, ref, dt, early, *, controller=None, coast=0):
    model = rig.m
    model.opt.timestep = plate.opt.timestep = dt
    data = mj.MjData(model)
    item = mj.MjData(plate)
    data.time = item.time = z["t"][-1]
    data.qpos[:], data.qvel[:] = z["qpos"][-1], z["qvel"][-1]
    item.qpos[:], item.qvel[:] = z["shield"][-1], z["twist"][-1]
    motor = Motor(rig, ref, dt)
    motor.moment_origin = np.zeros(3)
    motor.total[:] = z["integrals"][-1]
    update(model, data)
    update(plate, item)
    prior = dict(com=z["com"], momentum=z["momentum"][-1:] - conserved(plate, item))
    check = splice(model, data, prior)
    n = len(ref.q[::2])
    w = {k: np.zeros((n, *v.shape[1:])) for k, v in z.items()}
    w["t"] = z["t"][-1] + np.arange(n) * dt
    w["q_cmd"] = ref.q[::2]
    with _CALLBACK_LOCK:
        previous = mj.get_mjcb_control()
        try:
            mj.set_mjcb_control(None)
            for i in range(n):
                update(model, data)
                update(plate, item)
                if data.nefc:
                    raise ArithmeticError("Contact during pickup")
                if controller and i % round(PERIOD / dt) == 0:
                    motor.levels = controller(i, data)
                w["u"][i] = motor.levels
                w["momentum"][i] = conserved(model, data) + conserved(plate, item)
                w["qpos"][i], w["qvel"][i] = data.qpos, data.qvel
                w["shield"][i], w["twist"][i] = item.qpos, item.qvel
                w["velocity"][i] = data.subtree_linvel[1]
                w["spin"][i] = data.subtree_angmom[1]
                w["com"][i] = data.subtree_com[1]
                w["integrals"][i] = motor.total
                if i == n - 1:
                    break
                if i < n - 1 - coast:
                    motor.step, motor.sub = i, 0
                    mj.set_mjcb_control(motor)
                else:
                    data.ctrl.fill(0)
                    data.qfrc_applied.fill(0)
                mj.mj_step(model, data)
                mj.set_mjcb_control(None)
                if i < n - 1 - coast and motor.sub != 4:
                    raise ArithmeticError("Expected RK4")
                if i < n - 1 - coast:
                    w["tau"][i] = motor.tau
                mj.mj_step(plate, item)
            if data.warning.number.any() or item.warning.number.any() or motor.range_excess:
                raise ArithmeticError("Invalid pickup integration")
        finally:
            mj.set_mjcb_control(previous)
    for k, v in [
        ("peak_torque_ratio", motor.effort_frac),
        ("peak_joint_rate_ratio", motor.peak_rate),
        ("peak_power_kW", motor.peak_watts * 0.001),
    ]:
        early[k] = max(early[k], v)
    return {k: np.concatenate([z[k][:-1], v]) for k, v in w.items()}, check, motor


def pickup_metrics(z, p, move, dt, attach):
    grasp = round(move.grasp / dt)
    clear = round(move.handoff / dt)
    end = clear + 1
    info = p.data["rack"]
    ax = np.array(info["axis"])
    a = np.array(info["a"])
    y, axis = socket(z["qpos"][grasp:end, 7:], p)
    slip = norm(np.cross(y - a, ax))
    pickup = dict(
        reach_s=DURATION,
        grasp_s=move.grasp,
        clear_s=move.handoff,
        grip_error_m=norm(y[0] - a - ax * info["length_m"] * SEAT),
        grip_pose_deg=(z["qpos"][grasp, 7:13] / D2R).tolist(),
        clear_pose_deg=(z["qpos"][clear, 7:13] / D2R).tolist(),
        relative_rate_deg_s=norm(z["qvel"][grasp, 6:]) / D2R,
        slide_error_m=float(np.max(slip)),
        slide_angle_deg=float(np.rad2deg(np.arctan2(norm(np.cross(axis, ax)), -axis @ ax)).max()),
        slide_m=float((y[-1] - y[0]) @ ax),
        work_kJ=float(z["integrals"][clear, 7] - z["integrals"][round(DURATION / dt), 7]) * 1e-3,
        change=attach,
    )
    pickup["passed"] = bool(
        max(attach.values()) < 1.0e-5
        and pickup["grip_error_m"] < 1.0e-6
        and pickup["relative_rate_deg_s"] < 1.0e-5
        and pickup["slide_error_m"] < 1.0e-6
        and pickup["slide_angle_deg"] < 1.0e-5
        and abs(pickup["slide_m"] - info["draw_m"]) < 1.0e-6
        and np.diff(y @ ax).min() > -1.0e-8
    )
    return pickup


def simulate(hardware, move, dt):
    trio, models, drive, trim = hardware
    first, rack, hand = trio
    loaded, stowed, ready, plate = models
    stroke = Move(move.name, move.turn_s, move.reaction, spin_weight=move.spin_weight)
    z, early, q0 = release((first, rack), (loaded, stowed, plate), stroke, dt)
    attach = None
    for model, duration, swing in ((stowed, move.reach_s, move.around_deg), (ready, move.pull_s, None)):
        t = np.arange(round(2 * duration / dt) + 1) * (0.5 * dt)
        ref = path(hand.plant, q0, t, duration, swing=swing)
        z, attach, _ = follow(model, plate, z, ref, dt, early)
        q0 = ref.q[-1]
    plants = (loaded, ready, plate)
    z, motor, ib, ic = fly(plants, drive, trim, move, dt, z, q0)
    pickup = pickup_metrics(z, hand.plant, move, dt, attach)
    pickup["passed"] &= not z["u"][: round(move.handoff / dt)].any()
    z["grasped"] = z["t"] >= move.grasp - 1e-8
    z["withdrawn"] = z["t"] >= move.handoff - 1e-8
    r = measure((first, hand), plants, drive, move, trim, z, motor, early, ib, ic, "hybrid")
    r["pickup"] = pickup
    r["numerical_pass"] &= pickup["passed"]
    r["crossings"] = [crossing(z, d) for d in (30, 60, 100)]
    event = check_event((first, rack), z, round(move.release / dt))
    return z, r, event


def approach(plant, survey, move):
    """Separate nominal reach obstructions from the dynamic replay checks."""
    from .ms_aperture import gap, hits, transform

    info = plant.data["rack"]
    trial = np.deg2rad(info["wrist_locked"]["trial_deg"])
    p, axis = socket(trial, plant)
    n = np.array(info["axis"])
    g = info["a"] + n * info["length_m"] * info["wrist_locked"]["at_fraction"]
    np.testing.assert_allclose(p, g, atol=1.0e-6)
    np.testing.assert_allclose(axis, -n, atol=1.0e-6)
    cap = plant.scan["armour"]["l"]["link"]
    q = plant.q.copy()
    q[:6] = trial
    pose = fk(plant.joints, q)
    for link in ("fore_l", cap):
        transform(survey.objects[link], *pose[link])
    interference = hits(survey.objects["fore_l"], survey.objects[cap])
    q[:5] = np.deg2rad(SWING)
    times = np.linspace(0, move.reach_s, 1561)

    def near(angle):
        x = path(plant, q, times, move.reach_s, swing=angle).q
        pos, rot = fk(plant.joints[:6], x[:, :6])["palm_l"]
        first = None
        clearance = np.inf
        for t, centre, orient in zip(times, pos, rot, strict=True):
            transform(survey.left_fore, centre, orient)
            d = gap(survey.hilt, survey.left_fore)
            if d <= 0 or hits(survey.hilt, survey.left_fore):
                if first is None:
                    first = float(DURATION + t)
                clearance = 0.0
            else:
                clearance = min(d, clearance)
        return dict(swing_deg=angle, first_wrist_contact_s=first, wrist_gap_m=clearance)

    transform(survey.hilt, np.zeros(3), np.eye(3))
    return dict(
        witness_forearm_cap=interference,
        samples=len(times),
        direct=near(0.0),
        around=near(move.around_deg),
    )


def prepare(h, folder, source):
    from .ms_armed_mesh import Survey
    from .ms_audit import contact_file

    trio, models, _, trim = h
    for label, craft in zip(("loaded", "rack", "grip"), trio, strict=True):
        p = craft.plant
        urdf(
            "rx78_draw_" + label, p.blocks, p.ports, folder / "rigs" / (label + ".urdf"), table=p.joints
        )
        contact_file(craft, folder / "rigs" / (label + ".xml"))
    write(folder / "trim.json", trim)
    return Survey(source, "rifle", trio[0], models[0])


def run(folder=OUT, source=UNPACKED, *, move=None, integrate=simulate):
    move = move or candidate()
    h = hardware(folder / "rigs")
    trio, _, drive, trim = h
    survey = prepare(h, folder, source)
    write(folder / "input.json", asdict(move))
    write(folder / "approach.json", approach(trio[1].plant, survey, move))
    for tag, dt in (("result", 0.002), ("refined", 0.001)):
        z, row, event = integrate(h, move, dt)
        row.update(geometry((trio[0], trio[2]), drive, z, row, survey, rack=trio[1].plant))
        write(folder / (tag + ".json"), row)
        if not row["strict_pass"]:
            raise ArithmeticError((tag, row["first_intersection"], row["pickup"]))
        if tag == "result":
            first = row
            base = z
            release_event = event
        print(
            tag,
            "60 m",
            row["t60_s"],
            "s",
            row["fuel_kg"],
            "kg",
            row["surface"]["min_hilt_gap_m"],
            "m",
            flush=True,
        )
    for key in ("t60_s", "cut_speed_m_s", "max_cross_m", "fuel_kg", "joint_work_kJ"):
        np.testing.assert_allclose(row[key], first[key], rtol=1.0e-5, atol=2.0e-3)
    final = record_state(trio[2], dict(base, H=base["spin"]), -1)
    final["nozzle_axes"] = trim["axes"]
    write(folder / "final_state.json", final)
    write(folder / "event.json", release_event)
    write(folder / "samples.json", samples(base, first))
    np.savez_compressed(folder / "flight.npz", **base)
    return first, row


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, default=UNPACKED)
    parser.add_argument("--output", type=Path, default=OUT)
    args = parser.parse_args()
    run(args.output, args.archive)
