"""RX guard, deliberate shield release and free drift with retained right-hand gear.

The nominal latch state is a point on a smooth, reversing 21-joint stroke.
The parameterized controller solves for velocities at this instant. The event
does not assign a separation kick or change the generalized velocities.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .build import urdf, write
from .clearance import audit
from .common import D2R, fk
from .condition import assemble, number
from .controller import record_state
from .counterstroke import Manipulation
from .flight import norm
from .impact import event
from .impulse import Throw
from .ms_cargo import MASS
from .ms_guard import cover
from .ms_inputs import UNPACKED
from .ms_model import FOLDER, REACH_PROFILE, ROLL_PROFILE
from .ms_trials import read
from .payload import free_plate, motion, simulate
from .state_study import write_rows

OUT = FOLDER / "armed"
ITEMS = ("rifle", "launcher", "hilt")
MODES = ("throw", "gentle", "keep", "open")
SWING = (-13.0, 26.0, 0.0, 59.0, 71.0)
VIA = (14.0, 41.0, -27.0, 73.0, 62.0)
GOAL = (54.3, -2.4, -89.2, 49.3, 47.3)
STANDARD = (30.4, 7.5, -50.8, 72.9, 32.6)
GUARD_S = 3.2
HOLD_S = 0.64
START = 2 * GUARD_S + HOLD_S
DURATION = 1.12
COAST = 4.0
RIGHT = (0.0, -1.0, 0.0)
TOL_V = 0.001
TOL_ANGLE = 0.01


@dataclass(frozen=True)
class Trial:
    item: str = "rifle"
    mode: str = "throw"
    hand_kg: float = MASS
    shield_kg: float = 3000.0
    offset_ms: int = 0
    speed_m_s: float = 0.2
    extended: bool = True

    def __post_init__(self):
        if self.item not in ITEMS or self.mode not in MODES:
            raise ValueError("Select a rigid RX item and a shield action")
        if type(self.extended) is not bool:
            raise ValueError("extended must be a boolean")
        for field in ("hand_kg", "shield_kg", "speed_m_s"):
            if not number(getattr(self, field), field, 0.0):
                raise ValueError("Mass and reference speed must be positive")
        if type(self.offset_ms) is not int or self.offset_ms % 2 or abs(self.offset_ms) >= 500:
            raise ValueError("Use an even release offset in milliseconds inside the stroke")
        if self.mode in ("keep", "open") and self.offset_ms:
            raise ValueError("Timing perturbations require a moving release")

    @property
    def profile(self):
        return REACH_PROFILE if self.extended else ROLL_PROFILE

    @property
    def hand(self):
        return dict(item=self.item, mass_kg=float(self.hand_kg))

    @property
    def released(self):
        return self.mode != "keep"

    @property
    def speed(self):
        return self.speed_m_s * dict(throw=1.0, keep=1.0, gentle=0.5, open=0.0)[self.mode]


def rig(spec, folder):
    """Use exactly the hardware accepted by the general state solver."""
    loaded, retained = (
        assemble(spec.profile, right_hand=spec.hand, left_shield_kg=m, physical=True)
        for m in (spec.shield_kg, None)
    )
    for label, craft in (("loaded", loaded), ("retained", retained)):
        p = craft.plant
        urdf("rx78_" + label, p.blocks, p.ports, folder / (label + ".urdf"), table=p.joints)
        (folder / (label + ".xml")).write_text(p.xml)
    pc = loaded.plant.parts["fore_l"][-1]
    plate = free_plate(pc, folder)
    return (loaded, retained), (loaded.vehicle("native"), retained.vehicle("native"), plate)


def controller(plants, ready, spec):
    q = ready.copy()
    q[:5] = np.deg2rad(SWING)
    # Establish chest cover with both hands occupied. Give the right
    # shoulder a small outward bias to leave room for the shield edge.
    weights = np.array(
        [96.0, 40.0, 56.0, 72.0, 45.0, 25.0, 32.0, 35.0, 20.0, 24.0, 45.0, 25.0, 32.0, 35.0, 20.0, 24.0]
    )

    def prefer(x):
        a = 0.12 * (ready - x)
        a[[10, 16]] += 0.3 * np.exp(-x[[10, 16]] / (8.0 * D2R))
        a[6] += 0.50 if spec.extended else 0.10
        return a

    poses = [VIA, GOAL] if spec.extended else [STANDARD]
    corridor = Manipulation(plants[0], q, np.arange(5), np.deg2rad(poses), weights, bias=prefer)
    planner = Throw(plants, q, DURATION, 0.0, 0.0, margin=0.025, regularizer=5000.0)
    target = np.array(RIGHT) * spec.speed
    rates, _ = planner.plan(target)

    def sample(t):
        stroke = motion(q, rates, t, START, DURATION)
        idx = t < START
        # Retrace the guard in shape space. Both joint accelerations and
        # velocities vanish at the two ends and the central hold.
        guard = corridor.sample(np.minimum(t[idx], START - t[idx]), GUARD_S)
        stroke.q[idx] = guard.q
        stroke.dq[idx] = guard.dq * np.where(t[idx, None] <= GUARD_S, 1.0, -1.0)
        stroke.ddq[idx] = guard.ddq
        return stroke

    return dict(
        q=q,
        rates=rates,
        mode="aimed" if spec.released else "keep",
        start=START,
        duration=DURATION,
        coast=COAST,
        trajectory=sample,
        release_offset_s=spec.offset_ms * 0.001,
    )


def local_shield(z):
    """Convert the independent shield motion from world to hull coordinates."""
    x = z["qpos"]
    U = Rotation.from_quat(x[:, 3:7], scalar_first=True).inv()
    y = z["shield"]
    return U.apply(y[:, :3] - x[:, :3]), (
        U * Rotation.from_quat(y[:, 3:], scalar_first=True)
    ).as_matrix()


def check_event(crafts, z, j):
    """Cross-check two state changes using the actual pose and both hand loads."""
    before, after = crafts
    run = {k: z[k] for k in ("qpos", "qvel")}
    request = record_state(before, run, j)
    result = event(request, dict(release_shield=True))
    body = record_state(after, run, j)
    for name in ("com_m", "velocity_m_s", "omega_body_deg_s", "attitude_wxyz"):
        np.testing.assert_allclose(result["state"][name], body[name], atol=1.0e-8, rtol=1.0e-10)
    if body["right_hand"] != before.right_hand or "left_shield_kg" in result["state"]:
        raise ArithmeticError("Incorrect payload after release")
    ext = result["shield"]
    np.testing.assert_allclose(ext["com_m"], z["shield"][j, :3], atol=1.0e-9)
    np.testing.assert_allclose(abs(z["shield"][j, 3:] @ ext["attitude_wxyz"]), 1.0, atol=1.0e-9)
    np.testing.assert_allclose(ext["velocity_m_s"], z["twist"][j, :3], atol=1.0e-9)
    np.testing.assert_allclose(ext["omega_body_deg_s"], z["twist"][j, 3:] / D2R, atol=1.0e-9)
    return result


def measure(crafts, z, row, spec):
    attached, free = crafts
    pc = attached.plant.parts["fore_l"][-1]
    t = z["t"]
    j = int(np.argmin(abs(t - (row["release_s"] if spec.released else row["mid_s"]))))
    release = check_event(crafts, z, j) if spec.released else None
    stage = free if spec.released else attached
    pos = z["qpos"]
    a = Rotation.from_quat(pos[:, 3:7], scalar_first=True)
    angle = a.magnitude() / D2R
    q = pos[:, 7:]
    p, U = local_shield(z)
    g = int(np.argmin(abs(t - GUARD_S)))
    pre = int(np.argmin(abs(t - START)))
    # Keep the same remaining mass under observation even before the
    # topology change. The total COM of both parts is stationary throughout.
    v = (z["momentum"][:, :3] - spec.shield_kg * z["twist"][:, :3]) / free.plant.gross
    z["core_velocity"] = v
    z["latched"] = np.arange(len(t)) < j if spec.released else np.ones(len(t), bool)
    elbow, B = fk(free.plant.joints, q)["fore_l"]
    mount = elbow + B @ pc["center"]
    z["latch_gap"] = norm(p - mount)
    z["latch_angle"] = Rotation.from_matrix(B.transpose(0, 2, 1) @ U).magnitude() / D2R
    # Before release the same plate is a welded load. Afterwards it must
    # clear *every* link, including the forearm and the remaining adapter.
    proxy = audit("rx78", q, False, extra={"shield": (p, U, pc["size"])}, prototype=free.plant)
    z["angle_deg"] = angle
    z["core_spin_deg_s"] = norm(z["qvel"][:, 3:6]) / D2R
    goal = np.array(RIGHT) * (spec.speed if spec.released else 0.0)
    final = record_state(stage, {k: z[k] for k in ("qpos", "qvel")}, -1)
    vel = np.array(final["velocity_m_s"])
    velocity_error = float(norm(vel - goal))
    end_speed = float(norm(vel))
    reserved = bool(
        row["peak_joint_rate_ratio"] <= 1.0
        and row["peak_torque_ratio"] <= 1.0
        and row["joint_reserve"] > 0.0
    )
    balance = bool(
        max(row["balance_Ns"], row["balance_Nms"], row["balance_J"]) < 0.1
        and row["com_excursion_m"] < 1.0e-5
        and (not release or max(row["release_error"].values()) < 1.0e-5)
    )
    stable = bool(
        row["free_drift_deg"] <= TOL_ANGLE
        and row["final_rate_deg_s"] <= TOL_ANGLE
        and angle[-1] <= TOL_ANGLE
    )
    track = bool(row["max_tracking_deg"] < 0.002 and not z["u"].any())
    locked = z["latched"]
    mount_error = float(max(z["latch_gap"][locked].max(), z["latch_angle"][locked].max() * D2R))
    target_cover = cover(p[g], U[g], pc["size"])
    good = bool(
        reserved
        and balance
        and track
        and mount_error < 1.0e-6
        and proxy["passed"]
        and target_cover > 0.95
    )
    row.update(
        config=asdict(spec),
        guard_s=GUARD_S,
        guard_hold_s=HOLD_S,
        profile=spec.profile,
        via_deg=list(VIA) if spec.extended else None,
        guard_deg=list(GOAL if spec.extended else STANDARD),
        plate=pc,
        adapter=attached.plant.plate["adapter"],
        proxy=proxy,
        hardware_pass=reserved,
        tracking_pass=track,
        conservation_pass=balance,
        attachment_error=mount_error,
        cover=target_cover,
        guard_peak_deg=float(angle[: pre + 1].max()),
        guard_work_kJ=float(0.001 * z["integrals"][pre, 7]),
        stroke_work_kJ=float(0.001 * (z["integrals"][-1, 7] - z["integrals"][pre, 7])),
        release_index=j if spec.released else None,
        carrier_goal_m_s=goal.tolist(),
        carrier_m_s=vel.tolist(),
        carrier_speed_m_s=end_speed,
        velocity_error_m_s=velocity_error,
        core_at_mid_m_s=v[int(np.argmin(abs(t - row["mid_s"])))].tolist(),
        core_at_release_m_s=v[j].tolist() if spec.released else None,
        shield_at_end_m_s=z["twist"][-1, :3].tolist(),
        final_latch_gap_m=float(z["latch_gap"][-1]),
        final_angle_deg=float(angle[-1]),
        peak_angle_deg=float(angle.max()),
        stable=stable,
        numerical_pass=good,
        target_pass=bool(stable and velocity_error <= TOL_V),
        surface=None,
        strict_pass=None,
    )
    return release, final


def run(spec, folder, archive=None, *, steps=(0.002, 0.001), save=True):
    folder.mkdir(parents=True, exist_ok=True)
    crafts, plants = rig(spec, folder)
    args = controller(plants, crafts[0].q, spec)
    write(folder / "input.json", asdict(spec))
    if archive is not None:
        from .ms_armed_mesh import Survey

        survey = Survey(archive, spec.item, crafts[0], plants[0])
    rows = []
    for i, dt in enumerate(steps):
        z, r = simulate(plants, dt=dt, **args)
        packet, final = measure(crafts, z, r, spec)
        if archive is not None:
            r["surface"] = survey.check(z, r)
            r["strict_pass"] = bool(r["numerical_pass"] and r["target_pass"] and r["surface"]["clear"])
        rows.append(r)
        write(folder / ("refined.json" if i else "result.json"), r)
        if i == 0:
            if packet is not None:
                write(folder / "event.json", packet)
            else:
                (folder / "event.json").unlink(missing_ok=True)
            write(folder / "final_state.json", final)
            if save:
                np.savez_compressed(folder / "flight.npz", **z)
            else:
                (folder / "flight.npz").unlink(missing_ok=True)
    return rows


def compact(rows):
    r = rows[-1]
    keys = (
        "guard_work_kJ",
        "stroke_work_kJ",
        "peak_angle_deg",
        "shield_speed_m_s",
        "shield_spin_deg_s",
        "carrier_speed_m_s",
        "final_latch_gap_m",
        "final_angle_deg",
        "free_drift_deg",
        "final_rate_deg_s",
        "peak_torque_ratio",
        "peak_joint_rate_ratio",
        "work_kJ",
        "velocity_error_m_s",
        "fuel_kg",
    )
    return dict(
        **r["config"],
        **{k: r[k] for k in keys},
        box_cover=r["cover"],
        mesh_cover=r["surface"]["mesh_cover"] if r["surface"] else None,
        min_shield_gap_m=min(a["surface"]["min_gap_m"] for a in rows) if r["surface"] else None,
        all_numerical=all(a["numerical_pass"] for a in rows),
        all_target=all(a["target_pass"] for a in rows),
        both_pass=all(a["strict_pass"] for a in rows) if len(rows) == 2 and r["surface"] else None,
    )


def study(task):
    spec, folder, archive = task
    row = compact(run(spec, folder, archive))
    print(spec.item, spec.mode, row["both_pass"], round(row["work_kJ"], 2), flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument(
        "--archive", type=Path, help="Study folder (default assets/test-MS-models) or local ZIP"
    )
    source.add_argument("--numerical-only", action="store_true", help="Skip the mesh verification")
    parser.add_argument("--input", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--workers", type=int, default=6)
    opt = parser.parse_args()
    if not opt.archive and not opt.numerical_only and UNPACKED.is_dir():
        opt.archive = UNPACKED
    if opt.input:
        if not opt.output:
            parser.error("Custom actions need a separate --output")
        print(compact(run(Trial(**read(opt.input)), opt.output, opt.archive)))
        return
    folder = opt.output or OUT
    if not opt.archive and folder == OUT:
        parser.error(
            "For a numerical-only study select --output or pass --archive assets/test-MS-models"
        )
    tasks = [(Trial(item, mode), folder / item / mode, opt.archive) for item in ITEMS for mode in MODES]
    tasks.extend(
        (Trial(item, extended=False), folder / "standard" / item, opt.archive) for item in ITEMS
    )
    with ProcessPoolExecutor(opt.workers) as pool:
        rows = list(pool.map(study, tasks))
    write_rows("summary", rows, folder)
    if any(not (r["all_numerical"] and r["all_target"]) or r["both_pass"] is False for r in rows):
        raise SystemExit("A shield trajectory failed its checks")


if __name__ == "__main__":
    main()
