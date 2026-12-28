"""Follow a released shield and the carrier through a short turn and a dash.

One forward trajectory: preparation, release, counterstroke, hybrid turn,
two settling samples, fixed-valve burst, and free coast. Only the base and
shield initial conditions are prescribed. There are no velocity resets.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..simulate import _CALLBACK_LOCK
from .build import write
from .clearance import audit
from .common import D2R, G0, ISP, fk
from .controller import record_state
from .flight import PERIOD, Motor, norm
from .ms_aperture import fired
from .ms_armed import DURATION, SWING, check_event, local_shield
from .ms_armed import OUT as ARMED
from .ms_armed_mesh import Survey
from .ms_inputs import UNPACKED
from .ms_rush_plan import (
    BURN_S,
    COAST_S,
    FORWARD,
    GIMBAL_S,
    SETTLE_S,
    START,
    export_rigs,
    ray,
    relaxed_throw,
    rig,
    shoot,
    solve_trim,
    transition,
    valves,
)
from .payload import conserved, held, simulate, update
from .slew import step
from .state_study import write_rows

OUT = ARMED / "rush"
EXHAUST_SPEED = G0 * ISP
SIDE = ("rcs_outside_l",)
SHOULDER = ("shoulder_fore_l", "shoulder_aft_l")
PREPARE_S = 1.4
LIFT = (42.0, 67.0, 24.0, 100.0, 70.0)


def bias(angle, speed, body=False):
    """Requested carrier velocity in the initial frame. Shield goes the other way."""
    f = np.array([1.0, 0.0, 0.0]) if body else ray(15)
    v = speed * (np.cos(angle * D2R) * f - [0.0, np.sin(angle * D2R), 0.0])
    return tuple(v.tolist())


@dataclass(frozen=True)
class Move:
    name: str
    turn_s: float
    reaction: tuple
    closed: tuple = SIDE
    gate_s: float = 0.0
    lift: tuple = ()
    spin_weight: float | None = 0.001
    side_N: float = 0.0
    side_weight: float = 0.25
    retain: bool = False

    @property
    def handoff(self):
        if self.retain:
            return 0.0
        return PREPARE_S if self.lift else DURATION

    @property
    def release(self):
        if self.retain:
            return None
        return PREPARE_S if self.lift else DURATION / 2

    def __post_init__(self):
        clocks = np.array([self.turn_s, self.gate_s]) / PERIOD
        v = np.asarray(self.reaction)
        if self.retain and (self.lift or v.any()):
            raise ValueError("A retained shield cannot impart a separation impulse")
        if (
            not np.isfinite(clocks).all()
            or np.max(abs(clocks - clocks.round())) > 1.0e-8
            or self.turn_s < GIMBAL_S
            or not 0.0 <= self.gate_s <= self.turn_s
        ):
            raise ValueError("Turn and gating must be on the control clock")
        if (
            v.shape != (3,)
            or not np.isfinite(v).all()
            or (self.lift and (v.any() or len(self.lift) != 5))
        ):
            raise ValueError("The lifted release must be at rest")


CASES = {
    m.name: m
    for m in (
        Move("oblique", 1.64, bias(42, 0.18)),
        Move("side", 3.20, (0.0, -0.20, 0.0), closed=SHOULDER + SIDE),
        Move("back", 2.0, bias(25, 0.15, True)),
        Move("gentle", 2.40, (0.0, -0.06, 0.0)),
        Move("drop", 3.16, (0.0, 0.0, 0.0), SHOULDER, 1.2, LIFT, side_N=-12000.0),
        Move("keep", 2.72, (0.0, 0.0, 0.0), closed=(), retain=True),
    )
}
CONTROLS = {
    m.name: m
    for m in (
        Move("aft", 2.24, bias(0, 0.20)),
        Move("straight", 2.24, bias(0, 0.15, True)),
        Move("open", 2.52, (0.0, 0.0, 0.0)),
        Move("ungated", 2.24, (0.0, -0.20, 0.0), closed=()),
    )
}


def release(pair, plants, move, dt):
    """All cases start at the same configuration and with zero momentum."""
    q0 = pair[0].q.copy()
    q0[:5] = np.deg2rad(SWING)
    if move.retain:
        q = q0.copy()
        args = dict(start=0.0, duration=2 * PERIOD, rates=np.zeros_like(q))
    elif move.lift:
        q = q0.copy()
        q[:5] = np.deg2rad(move.lift)
        # Put the latch event exactly at the end of the lift. Only use
        # frames through that event; the next step belongs to the turn.
        args = dict(
            start=move.release - PERIOD,
            duration=2 * PERIOD,
            rates=np.zeros_like(q),
            trajectory=lambda t: transition(q0, q, move.release, t),
        )
    else:
        q = q0.copy()
        args = dict(
            start=0.0, duration=DURATION, rates=relaxed_throw(plants, q, move.reaction, move.spin_weight)
        )
    samples, row = simulate(
        plants, q=q0, mode="keep" if move.retain else "aimed", dt=dt, coast=dt, **args
    )
    ix = round(move.handoff / dt)
    z = {k: v[: ix + 1] for k, v in samples.items()}
    j = int(round((move.release or 0.0) / dt))
    m = plants[2].body_mass.sum()
    z.pop("retained_com")
    # Follow the identical set of material points (including rifle and
    # saber, excluding the shield) with and without a separation.
    body_mass = plants[0].mass - m
    z["com"] = (plants[0].mass * z["com"] - m * z["shield"][:, :3]) / body_mass
    z["velocity"] = (z["momentum"][:, :3] - m * z["twist"][:, :3]) / body_mass
    np.testing.assert_allclose(
        z["velocity"][j:], np.broadcast_to(move.reaction, z["velocity"][j:].shape), atol=2.0e-5
    )
    return z, row, q


def attitude(r, data, plan, q, i, move, stride):
    j = 2 * (i // stride) + 1
    if j < len(plan.omega):
        ref = plan.ref
        state = r.at(ref.q[j], ref.dq[j], ref.ddq[j], plan.omega[j])
        delta = plan.momentum[j + 1] - data.subtree_angmom[1]
        state.w[3:] = plan.rotation[j].inv().apply(delta) / PERIOD
    else:
        R = Rotation.from_quat(data.qpos[3:7], scalar_first=True)
        state = r.at(q)
        state.w[3:] = R.inv().apply(-data.subtree_angmom[1]) / PERIOD
    permitted = r.usable
    if i // stride >= round(move.gate_s / PERIOD):
        permitted = permitted & ~np.isin(r.names, move.closed)
    if j >= len(plan.omega):
        # The settling pulses occur with the rifle already lowered.
        permitted = permitted & ~np.isin(r.names, ["rcs_outside_r"])
    return valves(r, state, permitted, move.side_weight, move.side_N)


def rotate(z):
    """Global change of coordinates once, including moments about the origin."""
    for a in ("qpos", "shield"):
        z[a][:, :3] = START.apply(z[a][:, :3])
        R = START * Rotation.from_quat(z[a][:, 3:7], scalar_first=True)
        z[a][:, 3:7] = R.as_quat(scalar_first=True)
    for a in ("qvel", "twist", "com", "velocity", "spin", "momentum", "integrals"):
        z[a][:, :3] = START.apply(z[a][:, :3])
    for a in ("momentum", "integrals"):
        z[a][:, 3:6] = START.apply(z[a][:, 3:6])


def fly(plants, drive, trim, move, dt, initial, q0, *, mode="hybrid"):
    """Feed the measured state to a free-base RK4 servo at every substep."""
    _, r, plate = plants
    shield_mass = float(plate.body_mass.sum())
    q = np.deg2rad(trim["q_deg"])
    target = Rotation.from_quat(trim["goal_wxyz"], scalar_first=True)
    levels = np.zeros(r.ng)
    ids = [r.names.index(j) for j in trim["ports"]]
    levels[ids] = trim["thrust_N"]
    axes = np.array([trim["axes"][name] for name in drive.names])
    start = Rotation.from_quat(initial["qpos"][-1, 3:7], scalar_first=True)
    plan = shoot(r, q0, q, move.turn_s, start, START.inv() * target, initial["spin"][-1])
    m = r.m
    m.opt.timestep = plate.opt.timestep = dt
    data, item = mj.MjData(m), mj.MjData(plate)
    data.time = item.time = move.handoff
    data.qpos[:] = initial["qpos"][-1]
    data.qvel[:] = initial["qvel"][-1]
    item.qpos[:] = initial["shield"][-1]
    item.qvel[:] = initial["twist"][-1]
    # A counterfactual never lights the main engines when it misses the target.
    hybrid = mode == "hybrid"
    ignition = move.turn_s + SETTLE_S
    cut = ignition + (BURN_S if hybrid else 0.0)
    t = np.arange(round((cut + (COAST_S if hybrid else 0.0)) / dt) + 1) * dt
    ib, ic = round(ignition / dt), round(cut / dt)
    stride = round(PERIOD / dt)
    tr = np.arange(2 * len(t) - 1) * (dt / 2)
    ref = transition(q0, q0 if mode == "fixed" else q, move.turn_s, tr)
    motor = Motor(r, ref, dt)
    motor.moment_origin = np.zeros(3)
    motor.total[:] = initial["integrals"][-1]
    begin = drive.coordinates(drive.initial)
    end = drive.coordinates(axes)
    u = step(np.clip(tr / GIMBAL_S, 0.0, 1.0))[0][:, None, None]
    motor.steering = drive.directions(begin + u * (end - begin))
    if not drive.clear(end).all() or np.any(1.875 * norm(end - begin) / GIMBAL_S > drive.rate):
        raise ValueError("Unsafe main-engine pointing plan")
    z = {k: np.empty((len(t), v.shape[1])) for k, v in initial.items() if k != "t"}
    z.update(t=t + move.handoff, gimbal=motor.steering[::2].copy())
    z["lip"] = drive.sites(z["gimbal"])
    z["q_cmd"][:] = ref.q[::2]
    z["tau"].fill(0)
    with _CALLBACK_LOCK:
        previous = mj.get_mjcb_control()
        try:
            mj.set_mjcb_control(None)
            for i in range(len(t)):
                update(m, data)
                if not move.retain:
                    update(plate, item)
                if data.nefc:
                    raise ArithmeticError("Smooth reference needs contact feedback")
                if i % stride == 0:
                    if i < ib and hybrid:
                        motor.levels = attitude(r, data, plan, q, i, move, stride)
                    elif ib <= i < ic:
                        motor.levels = levels
                    else:
                        motor.levels = np.zeros(r.ng)
                z["qpos"][i], z["qvel"][i] = data.qpos, data.qvel
                z["com"][i] = data.subtree_com[1]
                z["spin"][i] = data.subtree_angmom[1]
                z["velocity"][i] = data.subtree_linvel[1]
                z["momentum"][i] = conserved(m, data)
                if move.retain:
                    pos, vel = held(m, data)
                    z["shield"][i], z["twist"][i] = pos, vel
                    for name, part in (("com", pos), ("velocity", vel)):
                        z[name][i] = (r.mass * z[name][i] - shield_mass * part[:3]) / (
                            r.mass - shield_mass
                        )
                else:
                    z["momentum"][i] += conserved(plate, item)
                    z["shield"][i], z["twist"][i] = item.qpos, item.qvel
                z["integrals"][i] = motor.total
                z["u"][i] = motor.levels
                if i == len(t) - 1:
                    break
                if i < ic:
                    motor.step, motor.sub = i, 0
                    mj.set_mjcb_control(motor)
                elif i == ic:
                    data.ctrl.fill(0)
                    data.qfrc_applied.fill(0)
                mj.mj_step(m, data)
                mj.set_mjcb_control(None)
                if i < ic:
                    if motor.sub != 4:
                        raise ArithmeticError("Expected RK4")
                    z["tau"][i] = motor.tau
                if not move.retain:
                    mj.mj_step(plate, item)
            if data.warning.number.any() or item.warning.number.any():
                raise ArithmeticError("Integration warning")
        finally:
            mj.set_mjcb_control(previous)
    # Splice the duplicate endpoint only after checking both free bodies.
    for name in ("com", "velocity", "qpos", "qvel", "shield", "twist", "momentum", "spin", "integrals"):
        np.testing.assert_allclose(z[name][0], initial[name][-1], atol=1.0e-7)
    n0 = len(initial["t"]) - 1
    first = dict(initial, gimbal=np.broadcast_to(drive.initial, (n0 + 1, *drive.initial.shape)))
    first["lip"] = drive.sites(first["gimbal"])
    z = {k: np.concatenate([first[k][:-1], v]) for k, v in z.items()}
    rotate(z)
    return z, motor, ib + n0, ic + n0


def measure(pair, plants, drive, move, trim, z, motor, early, ib, ic, mode, *, overlap=None):
    t = z["t"]
    dt = t[1]
    j = round((move.release or 0.0) / dt)
    h = round((move.handoff if overlap is None else DURATION) / dt)
    ignition = ib if overlap is None else round(overlap / dt)
    r = plants[1]
    q = z["qpos"][:, 7:]
    R = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
    target = Rotation.from_quat(trim["goal_wxyz"], scalar_first=True)
    err = (target.inv() * R).magnitude() / D2R
    omega = norm(z["qvel"][:, 3:6]) / D2R
    I, M = z["integrals"], z["momentum"]
    dif = M[:, :6] - I[:, :6]
    energy = M[:, 6] - I[:, 6] - I[:, 8]
    delta = z["com"] - z["com"][0]
    along = delta @ FORWARD
    side = norm(delta - along[:, None] * FORWARD)
    speed = norm(z["velocity"])
    cost = I[:, 9] / EXHAUST_SPEED
    latched = (np.arange(len(t)) < j) | move.retain
    aim_link = "palm_l" if "rack" in pair[1].plant.data else "fore_l"
    left = fk(pair[1].plant.joints, q)[aim_link][1][:, :, 0]
    pointing = R.apply(left)
    angle = np.arctan2(norm(np.cross(pointing, FORWARD)), pointing @ FORWARD) / D2R
    # The luminous blade is enabled only after clearing the shield, never
    # mid-stroke. Geometry is checked at full extension from the first sample.
    light = round(move.handoff / dt) + round(0.65 * move.turn_s / PERIOD) * round(PERIOD / dt)
    lit = (np.arange(len(t)) >= light) & (mode == "hybrid")
    z.update(
        along=along,
        cross=side,
        velocity_along=z["velocity"] @ FORWARD,
        speed=speed,
        error=err,
        omega=omega,
        fuel=cost,
        latched=latched,
        lit=lit,
        pointing_deg=angle,
    )
    lo, hi = r.range
    reserve = float(np.min(np.minimum(hi - q, q - lo) / (hi - lo)))
    metrics = dict(
        name=move.name,
        mode=mode,
        config=asdict(move),
        dt_s=dt,
        release_s=move.release,
        turn_start_s=t[h],
        turn_end_s=t[ib] - SETTLE_S,
        ignition_s=t[ignition] if ic > ib else None,
        blade_s=t[light] if lit.any() else None,
        cut_s=t[ic],
        total_s=t[-1],
        closed_from_s=t[h] + move.gate_s,
        gross_kg=plants[0].mass,
        retained_kg=r.mass,
        shield_kg=plants[2].body_mass.sum(),
        release_error=early["release_error"],
        input_rate_deg_s=early["rates_deg_s"],
        actual_carrier_m_s=z["velocity"][j].tolist(),
        reaction_m_s=speed[j],
        delta_along_m_s=z["velocity_along"][j],
        shield_m_s=z["twist"][j, :3].tolist(),
        shield_speed_m_s=norm(z["twist"][j, :3]),
        shield_spin_deg_s=norm(z["twist"][j, 3:]) / D2R,
        release_spin_Nms=norm(z["spin"][j]),
        throw_rotation_deg=((START.inv() * R[h]).as_rotvec() / D2R).tolist(),
        requested_deg=(START.inv() * target).magnitude() / D2R,
        requested_rotvec_deg=((START.inv() * target).as_rotvec() / D2R).tolist(),
        turn_from_handoff_deg=(R[h].inv() * target).magnitude() / D2R,
        turned_deg=(R[h].inv() * R[ib]).magnitude() / D2R,
        end_rotvec_deg=((R[h].inv() * R[ib]).as_rotvec() / D2R).tolist(),
        peak_rate_deg_s=float(omega.max()),
        error_deg=err[ib],
        blade_error_deg=angle[ib],
        final_error_deg=err[-1],
        final_rate_deg_s=omega[-1],
        fuel_kg=cost[-1],
        turn_fuel_kg=cost[ignition],
        burst_fuel_kg=cost[ic] - cost[ignition],
        joint_work_kJ=I[-1, 7] * 0.001,
        prepare_work_kJ=I[h, 7] * 0.001,
        turn_work_kJ=(I[ib, 7] - I[h, 7]) * 0.001,
        jet_work_MJ=I[-1, 8] * 1.0e-6,
        peak_torque_ratio=max(motor.effort_frac, early["peak_torque_ratio"]),
        peak_joint_rate_ratio=max(motor.peak_rate, early["peak_joint_rate_ratio"]),
        peak_power_kW=max(motor.peak_watts * 1.0e-3, early["peak_power_kW"]),
        reserve=reserve,
        track_deg=float(abs(q - z["q_cmd"]).max() / D2R),
        steer_deg_s=float(norm(np.diff(drive.coordinates(z["gimbal"]), axis=0)).max() / dt / D2R),
        balance_J=float(abs(energy).max()),
        balance_Ns=float(norm(dif[:, :3]).max()),
        balance_Nms=float(norm(dif[:, 3:]).max()),
        turn_end_velocity_m_s=z["velocity"][ib].tolist(),
        turn_end_spin_Nms=norm(z["spin"][ib]),
    )
    if ib < ic:

        def passage(m):
            if along[-1] < m:
                return None
            k = np.flatnonzero(along >= m)[0]
            return float(np.interp(m, along[k - 1 : k + 1], t[k - 1 : k + 1]))

        drift = (R[ic].inv() * R[ic:]).magnitude() / D2R
        impulses = z["u"][:-1].sum(0) * dt
        # The trim check starts once arm motion and moment corrections end.
        duration = BURN_S if overlap is None else t[ic] - t[ib]
        acc = (z["velocity_along"][ic] - z["velocity_along"][ib]) / duration
        metrics.update(
            t30_s=passage(30.0),
            t60_s=passage(60.0),
            t100_s=passage(100.0),
            acceleration_m_s2=acc,
            cut_speed_m_s=speed[ic],
            cut_along_m_s=z["velocity_along"][ic],
            cut_velocity_m_s=z["velocity"][ic].tolist(),
            coast_drift_deg=float(drift.max()),
            cut_distance_m=along[ic],
            final_distance_m=along[-1],
            max_cross_m=float(side.max()),
            closing_velocity_m_s=norm(z["velocity"][ic] - z["twist"][ic, :3]),
            impulse_Ns={name: float(x) for name, x in zip(r.names, impulses, strict=True) if x > 1.0e-6},
        )
        np.testing.assert_allclose(impulses.sum() / EXHAUST_SPEED, cost[-1], atol=1.0e-7)
        metrics["numerical_pass"] = bool(
            max(metrics[k] for k in ("balance_J", "balance_Ns", "balance_Nms")) < 0.1
            and (move.retain or max(early["release_error"].values()) < 1.0e-5)
            and reserve > 0
            and not motor.range_excess
            and metrics["peak_torque_ratio"] <= 1.0
            and metrics["peak_joint_rate_ratio"] <= 1.0
            and metrics["track_deg"] < 0.002
            and metrics["steer_deg_s"] < min(drive.rate) / D2R
            and max(err[ib:].max(), angle[ib:].max()) < 0.01
            and omega[ib:].max() < 0.001
            and abs(acc - trim["acceleration_m_s2"]) < 0.001
            and not z["u"][ic:].any()
            and not z["tau"][ic:].any()
        )
    return metrics


def geometry(pair, drive, z, row, survey, *, rack=None):
    """Reject a candidate at the first predicted intersection.

    A screening rollout deliberately has no contact forces on the detached
    shield. Its continuation past a predicted hit cannot certify a flight.
    """
    y, B = local_shield(z)
    pc = pair[0].plant.parts["fore_l"][-1]
    shots = fired(z["u"])

    def segment(s, plant):
        return audit(
            "rx78",
            z["qpos"][s, 7:],
            shots[s],
            steering=dict(zip(drive.ids, z["gimbal"][s].transpose(1, 0, 2), strict=True)),
            sites=dict(zip(drive.ids, z["lip"][s].transpose(1, 0, 2), strict=True)),
            extra={"shield": (y[s], B[s], pc["size"])},
            prototype=plant,
        )

    if rack is None:
        proxy = segment(slice(None), pair[1].plant)
    else:
        # The shaft occupies one seat at a time. Test the transfer
        # configuration in both descriptions and preserve global indices.
        split = int(np.argmax(z["grasped"]))
        if not split or not z["grasped"][split:].all():
            raise ValueError("Expected one transition from the rack to the hand")
        proxy = segment(slice(None, split + 1), rack)
        second = segment(slice(split, None), pair[1].plant)
        for category in ("body", "plume"):
            for key, i in second[category].items():
                proxy[category].setdefault(key, split + i)
        proxy.update(samples=len(y), transfer_index=split, passed=proxy["passed"] and second["passed"])
    surface = survey.check(z, row, steering=drive.ids) if survey else None
    events = [
        (float(z["t"][i]), "proxy_" + k, name) for k in ("body", "plume") for name, i in proxy[k].items()
    ]
    if surface:
        events += [(time, "mesh", name) for name, time in surface["contacts"].items()]
        events += [(hit["first_s"], "exhaust", name) for name, hit in surface["exhaust"]["hits"].items()]
    obstacle = None
    if events:
        first, kind, key = min(events)
        obstacle = dict(time_s=first, kind=kind, pair=key)
    return dict(
        proxy=proxy,
        surface=surface,
        first_intersection=obstacle,
        strict_pass=bool(row.get("numerical_pass") and proxy["passed"] and surface and surface["clear"]),
    )


def counterfactual(pair, plants, drive, move, dt, trim, initial, q, early, mode):
    z, motor, ib, ic = fly(plants, drive, trim, move, dt, initial, q, mode=mode)
    row = measure(pair, plants, drive, move, trim, z, motor, early, ib, ic, mode)
    check = geometry(pair, drive, z, row, None)
    return {
        k: row[k]
        for k in (
            "mode",
            "error_deg",
            "blade_error_deg",
            "turned_deg",
            "final_rate_deg_s",
            "turn_work_kJ",
            "turn_fuel_kg",
            "end_rotvec_deg",
            "peak_torque_ratio",
            "peak_joint_rate_ratio",
            "reserve",
        )
    } | {"proxy": check["proxy"]}


def run(move, folder, source=UNPACKED, *, steps=(0.002, 0.001), save=True, compare=True):
    """Calibrate and independently replay one motion at each integration step."""
    folder.mkdir(parents=True, exist_ok=True)
    pair, plants, drive = rig(folder, retain=move.retain)
    active = pair[0] if move.retain else pair[1]
    if not set(move.closed).issubset(plants[1].names):
        raise ValueError("Invalid inhibit list")
    trim = solve_trim(active, plants[1], drive)
    write(folder / "trim.json", trim)
    write(folder / "input.json", asdict(move))
    survey = Survey(source, "rifle", pair[0], plants[0]) if source else None
    rows = []
    for k, dt in enumerate(steps):
        initial, early, q = release(pair, plants, move, dt)
        z, motor, ib, ic = fly(plants, drive, trim, move, dt, initial, q)
        event = None if move.retain else check_event(pair, z, round(move.release / dt))
        row = measure(pair, plants, drive, move, trim, z, motor, early, ib, ic, "hybrid")
        row.update(geometry(pair, drive, z, row, survey))
        if not k:
            path = folder / "flight.npz"
            if save and row["strict_pass"]:
                np.savez_compressed(path, **z)
                if event:
                    write(folder / "event.json", event)
                else:
                    (folder / "event.json").unlink(missing_ok=True)
                # The state solver requires the *whole* active vehicle COM.
                # Recombine the benchmark mass and the attached plate before
                # its independent reconstruction from qpos and qvel.
                state = dict(z, H=z["spin"])
                if move.retain:
                    alpha = row["shield_kg"] / row["gross_kg"]
                    state["com"] = (1 - alpha) * z["com"] + alpha * z["shield"][:, :3]
                    state["velocity"] = (1 - alpha) * z["velocity"] + alpha * z["twist"][:, :3]
                final = record_state(active, state, -1)
                final["nozzle_axes"] = trim["axes"]
                write(folder / "final_state.json", final)
            else:
                for old in (path, folder / "event.json", folder / "final_state.json"):
                    old.unlink(missing_ok=True)
        if compare and row["strict_pass"]:
            row["ablation"] = {
                mode: counterfactual(pair, plants, drive, move, dt, trim, initial, q, early, mode)
                for mode in ("fixed", "ambac")
            }
        if row["first_intersection"]:
            # Keep failure diagnostics only. No invalid speed or flight
            # duration is eligible for a comparison with accepted dashes.
            row = {
                key: row[key]
                for key in (
                    "name",
                    "dt_s",
                    "config",
                    "release_s",
                    "turn_start_s",
                    "proxy",
                    "surface",
                    "first_intersection",
                    "strict_pass",
                )
            }
        write(folder / ("refined.json" if k else "result.json"), row)
        rows.append(row)
    return rows


def compact(rows):
    r = rows[-1]
    summary = dict(name=r["name"], both_pass=len(rows) == 2 and all(a["strict_pass"] for a in rows))
    if not summary["both_pass"]:
        hit = next((a["first_intersection"] for a in rows if a["first_intersection"]), None)
        if hit:
            summary.update(first_s=hit["time_s"], obstacle=hit["pair"], kind=hit["kind"])
        return summary
    keys = (
        "release_s",
        "turn_start_s",
        "ignition_s",
        "blade_s",
        "cut_s",
        "total_s",
        "t30_s",
        "t60_s",
        "t100_s",
        "reaction_m_s",
        "delta_along_m_s",
        "shield_speed_m_s",
        "shield_spin_deg_s",
        "turn_fuel_kg",
        "burst_fuel_kg",
        "fuel_kg",
        "joint_work_kJ",
        "cut_speed_m_s",
        "cut_distance_m",
        "acceleration_m_s2",
        "final_distance_m",
        "max_cross_m",
        "requested_deg",
        "turn_from_handoff_deg",
        "error_deg",
        "blade_error_deg",
        "final_rate_deg_s",
        "peak_torque_ratio",
        "peak_joint_rate_ratio",
        "balance_Ns",
        "balance_Nms",
        "balance_J",
    )
    summary.update({k: r[k] for k in keys})
    summary["shield_gap_m"] = min(a["surface"]["min_gap_m"] for a in rows)
    if "ablation" in r:
        for mode, entry in r["ablation"].items():
            summary[mode + "_error_deg"] = entry["error_deg"]
            summary[mode + "_rate_deg_s"] = entry["final_rate_deg_s"]
    summary["speed_diff_m_s"] = abs(r["cut_speed_m_s"] - rows[0]["cut_speed_m_s"])
    summary["fuel_diff_kg"] = abs(r["fuel_kg"] - rows[0]["fuel_kg"])
    return summary


def study(task):
    move, folder, source = task
    row = compact(run(move, folder, source))
    print(move.name, row["both_pass"], row.get("obstacle", row.get("t60_s")), flush=True)
    return row


def variant_path(output, move):
    return output / "retimed" / f"{move.name}_{round(move.turn_s * 1000)}ms"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, default=UNPACKED)
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--case", choices=list(CASES | CONTROLS))
    parser.add_argument("--turn-s", type=float, help="Replan one case at a multiple of 40 ms")
    opt = parser.parse_args()
    moves = CASES | CONTROLS
    if opt.turn_s is not None and not opt.case:
        parser.error("Choose a single --case to replan the turn")
    if opt.case:
        move = moves[opt.case]
        folder = opt.output / opt.case
        if opt.turn_s is not None:
            try:
                move = replace(move, turn_s=opt.turn_s)
            except ValueError as e:
                parser.error(str(e))
            folder = variant_path(opt.output, move)
            print("Saving retimed case to", folder)
        try:
            study((move, folder, opt.archive))
        except ValueError as e:
            if str(e) != "Infeasible jet demand":
                raise
            parser.error(
                "The selected turn requires more attitude thrust than the permitted valves allow"
            )
        return
    export_rigs(opt.output / "rigs")
    jobs = [(m, opt.output / m.name, opt.archive) for m in moves.values()]
    with ProcessPoolExecutor(opt.workers) as pool:
        rows = list(pool.map(study, jobs))
    if {row["name"] for row in rows if row["both_pass"]} != set(CASES):
        raise ArithmeticError("Recheck candidate feasibility before publishing")
    write_rows("summary", rows, opt.output)
    from .ms_rush_scores import compare

    compare(opt.output, CASES)


if __name__ == "__main__":
    main()
