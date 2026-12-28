"""Rest-to-rest translation on one free MuJoCo state, optionally re-aim in flight.

All distances refer to the mass center. Fixed-direction RCS valves act only
at their own physical sites. An internal change of shape can keep the trunk
orientation fixed throughout, or steer it during ballistic flight.
"""

import argparse
from dataclasses import asdict, dataclass
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .dynamics import G0, ISP, Controller
from .experiment import RESULTS
from .mission import E_REF, M_REF, T_REF, Weights
from .omni_map import GUARD, MOUNT, STANCES, make, stance
from .origin_study import write_json
from .simulate import clearance, simulate
from .soles import HOME, Action
from .spatial import Connection, quaternion, rotation
from .spatial_export import angles, orientation
from .steering import Geometric
from .verniers import lengths, unit

SPEED = Weights(0.0, 0.0, 1.0)
READY_OPTIONS = tuple(n for n in STANCES if n not in ("bend", "full90"))
DEFLECTION = 1.0e-3
RANGE_M = 1.0e-4
V_STOP = 1.0e-5
ZERO = np.zeros(3)


class Drive(Controller):
    def __init__(self, rig, ref, levels, *, law=None):
        self.steps = (ref.shape[1] - 1) // 2
        self.frequency = 30.0
        self.path = ref
        self.jets = rig.bank
        self.levels = levels
        self.law = law
        self.stage_rates = np.zeros(rig.m.nu)
        self.setup(rig.m)

    def apply_jets(self, m, d, i):
        np.maximum(self.stage_rates, np.abs(d.qvel[6:]), out=self.stage_rates)
        if self.law is not None and self.stage is None:
            self.levels = self.law.command(m, d, self.step)
        return self.jets.apply(m, d, self.levels)


def burn_options(lp, direction, weights):
    """Choose at each throttle fraction the minimum sum of one-way forces."""
    n = unit(direction)
    full, _ = lp.radial(n)
    if full < 1.0e-5:
        raise ValueError("该姿势无法沿指定方向作零力矩平移。")
    ratios = [1.0] if not weights.fuel else [1.0, 0.95, 0.90, 0.8, 0.7, 0.6, 0.5, 0.4, 0.25, 0.1]
    for ratio in ratios:
        f = full * ratio
        u = lp.solve(np.r_[n * f, ZERO])
        yield float(f), u


@dataclass
class Burn:
    duration: float
    push_s: float
    coast_s: float
    brake_s: float
    speed: float
    push_kN: float
    brake_kN: float
    push: list
    brake: list
    fuel_kg: float
    cost: float


def schedule(length, mass, drive, brake, *, mandatory_coast=0.0, turn_work=0.0, weights=SPEED):
    """Minimize time/fuel for each throttle pair, including optional free drift.

    D = v*(T_coast + k*v), k = (1/a_push+1/a_brake)/2.
    Fuel = c*v. A prescribed minimum coast may be used to turn the trunk.
    """
    if (
        not 0 < length
        or not np.isfinite(length + mass + mandatory_coast)
        or mandatory_coast < 0
        or mass <= 0
    ):
        raise ValueError("Invalid distance, mass or coast")
    if turn_work < 0 or (turn_work > 0 and not mandatory_coast):
        raise ValueError("Turn energy requires a nonzero minimum coast")
    best = None
    brake = list(brake)
    for f, u in drive:
        for b, z in brake:
            ta, tb = mass / (1000 * f), mass / (1000 * b)
            k = 0.5 * (ta + tb)
            c = (u.sum() * ta + z.sum() * tb) * 1000 / (ISP * G0)
            max_v = 2 * length / (mandatory_coast + np.sqrt(mandatory_coast**2 + 4 * k * length))
            slope = k + c * weights.fuel * T_REF / (weights.time * M_REF)
            v = min(max_v, np.sqrt(length / slope))
            if turn_work and weights.work:
                # A longer drift can carry the same body turn more slowly.
                # W = W_unit / coast^2. Its derivative in v increases on
                # the entire feasible interval, so there is a unique optimum.
                gamma = 2 * weights.work * T_REF * turn_work / (weights.time * E_REF)
                lo, hi = 0.0, v
                for _ in range(52):
                    x = 0.5 * (lo + hi)
                    a = length / x**2
                    if slope - a + gamma * (a + k) / (length / x - k * x) ** 3 < 0.0:
                        lo = x
                    else:
                        hi = x
                v = lo
            coast = max(mandatory_coast, length / v - k * v)
            duration = (ta + tb) * v + coast
            fuel = c * v
            score = weights.loss(fuel, turn_work / coast**2 if turn_work else 0.0, duration)
            if best is None or score < best.cost:
                best = Burn(
                    duration, ta * v, coast, tb * v, v, f, b, u.tolist(), z.tolist(), fuel, score
                )
    if best is None:
        raise ValueError("No feasible throttle pair")
    return best


def check_levels(geom, supply, levels):
    u = np.asarray(levels, float)
    if (
        u.shape[-1] != len(geom.bank.sites)
        or not np.isfinite(u).all()
        or u.min() < -1.0e-7
        or (u @ geom.bank.hoses.T - supply.caps()).max() > 1.0e-7
        or u.sum(axis=-1).max() > supply.total + 1.0e-7
        or np.any(u[..., ~geom.clear] > 1.0e-9)
    ):
        raise ValueError("推力超出阀门上限、共用供给上限，或排气锥受阻。")
    return np.maximum(u, 0.0)


def angle(goal, q):
    return np.rad2deg((goal.inv() * rotation(q)).magnitude())


def retime(seconds, work_kJ, weights):
    return weights.period(dict(work=work_kJ * 1.0e3 * seconds**2, fuel=0), seconds)


class Flight:
    def __init__(self, rig, supply, pose, start=None, resolution=1):
        self.rig = rig
        self.supply = supply
        self.d = d = mj.MjData(rig.m)
        self.start = Rotation.identity() if start is None else start
        d.qpos[3:7] = quaternion(self.start)
        d.qpos[7:] = pose
        mj.mj_forward(rig.m, d)
        self.center = d.subtree_com[1].copy()
        self.res = resolution
        self.runs = []
        self.stages = []
        self.peak_pressure = 0.0
        self.peak_group = 0.0
        self.min_cone = 1.0e10

    def phase(
        self, key, T, *, levels=None, curve=None, rate=90.0, check_motion=False, law=None, steps=None
    ):
        if T < 1.0e-7:
            return
        rig, d = self.rig, self.d
        m = rig.m
        q = d.qpos[7:].copy()
        n = (
            steps
            if steps is not None
            else self.res
            * (max(640, int(np.ceil(T * 160))) if curve is not None else max(80, int(np.ceil(T * 72))))
        )
        if curve is not None:
            ref = curve(2 * n, T)
        else:
            ref = np.zeros((3, 2 * n + 1, m.nu))
            ref[0] = q
        if np.max(abs(q - ref[0, 0])) > 1.0e-6:
            raise ValueError("Maneuver would reset joints")
        idle = levels is None and law is None
        u = np.zeros(len(rig.bank.sites)) if levels is None else np.asarray(levels)
        moving = not idle and curve is not None
        if moving and (law is None or not hasattr(law, "verify")):
            raise ValueError("A moving valve needs a time-dependent plume check")
        if not idle and not moving:
            geom = rig.geometry(q, extra=GUARD)
            u = check_levels(geom, self.supply, u)
        m.opt.timestep = T / n
        plan = Action(key, T, tuple(q))
        servo = Drive(rig, ref, u, law=law)
        t0 = d.time
        run = simulate(m, plan, np.deg2rad(rate), controller=servo, state=d)
        run.validate(closed=curve is None, stationary=not check_motion, inertial=False)
        if abs(d.time - t0 - T) > 1.0e-8:
            raise AssertionError("Time discontinuity")
        d.ctrl.fill(0.0)
        d.qfrc_applied.fill(0.0)
        a = run.data
        s = run.stats
        if idle:
            err = a["com"] - a["com"][0] - a["t"][:, None] * a["com_vel"][0]
            if lengths(err).max() > 2.0e-5 or s["propellant_kg"] > 1.0e-12:
                raise AssertionError("Spurious engine impulse during coast")
        else:
            forces = a["jet_force"].reshape(n + 1, -1, 3)
            levels = lengths(forces) / 1000
            if moving:
                self.min_cone = min(self.min_cone, law.verify(run, levels, servo.stage_rates))
                self.sweep = law
            else:
                levels = check_levels(geom, self.supply, levels)
                on = np.max(levels, axis=0) > 1.0e-8
                if on.any():
                    self.min_cone = min(self.min_cone, geom.clearance[on].min() + GUARD)
                if s["tracking_error_deg"] > 1.0e-5:
                    raise AssertionError("Active plume clearance requires stationary joints")
            self.peak_pressure = max(self.peak_pressure, levels.sum(1).max())
            self.peak_group = max(self.peak_group, (levels @ rig.bank.hoses.T).max())
        F = a["jet_force"].reshape(n + 1, -1, 3).sum(1)
        M = np.cross(
            a["jet_position"].reshape(n + 1, -1, 3) - a["com"][:, None, :],
            a["jet_force"].reshape(n + 1, -1, 3),
        ).sum(1)
        self.stages.append(
            dict(
                phase=key,
                start_s=t0,
                end_s=d.time,
                duration_s=T,
                max_angle_deg=float(max(angle(self.start, a["qpos"][:, 3:7]))),
                max_force_N=lengths(F).max(),
                max_moment_Nm=lengths(M).max(),
                end_velocity=a["com_vel"][-1].tolist(),
                end_position=(a["com"][-1] - self.center).tolist(),
                fuel_kg=s["propellant_kg"],
                work_kJ=s["positive_work_J"] / 1.0e3,
                levels=u.tolist() if law is None else None,
            )
        )
        self.runs.append(run)

    def finish(
        self, goal, position, *, stop=True, pointing=True, expected_velocity=None, coast=2.0, strict=True
    ):
        m, d = self.rig.m, self.d
        if np.any(d.ctrl) or np.any(d.qfrc_applied) or np.any(d.xfrc_applied):
            raise AssertionError("Powered hold")
        cutoff = d.time
        hold = []
        q0 = d.qpos[7:].copy()
        m.opt.timestep = coast / (400 * self.res)
        for j in range(400 * self.res + 1):
            if j:
                mj.mj_step(m, d)
            mj.mj_fwdKinematics(m, d)
            mj.mj_fwdVelocity(m, d)
            mj.mj_subtreeVel(m, d)
            hold.append(np.r_[d.time - cutoff, d.qpos, d.qvel, d.subtree_com[1], d.subtree_linvel[1]])
        h = np.array(hold)
        gap = clearance(m, h[:, 1 : m.nq + 1], 1)
        if gap <= 0:
            raise AssertionError("Collision in free drift")
        self.hold = h[:: 10 * self.res]
        if np.any(d.warning.number):
            raise AssertionError("Warning during drift")
        at = angle(goal, h[:, 4:8])
        rate = np.rad2deg(lengths(h[:, m.nq + 4 : m.nq + 7]))
        expected = ZERO if expected_velocity is None else np.asarray(expected_velocity)
        miss = h[:, -6:-3] - self.center - position - h[:, :1] * expected
        v = h[:, -3:] - expected

        def high(k):
            return max(x.stats[k] for x in self.runs)

        def total(k):
            return sum(x.stats[k] for x in self.runs)

        peak = max(p["max_angle_deg"] for p in self.stages)
        s = dict(
            total_s=cutoff,
            hold_s=coast,
            hold_error_deg=at.max(),
            hold_rate_deg_s=rate.max(),
            joint_drift_deg=np.rad2deg(abs(h[:, 8 : 1 + m.nq] - q0)).max(),
            hold_position_m=lengths(miss).max(),
            hold_velocity_m_s=lengths(v).max(),
            end_velocity=h[0, -3:].tolist(),
            end_position=(h[0, -6:-3] - self.center).tolist(),
            cutoff_angle_deg=at[0],
            cutoff_rate_deg_s=rate[0],
            peak_angle_deg=peak,
            peak_rate_deg_s=high("peak_omega_deg_s"),
            fuel_kg=total("propellant_kg"),
            work_kJ=total("positive_work_J") / 1000.0,
            clearance_m=min(gap, min(x.stats["min_clearance_m"] for x in self.runs)),
            plume_lower_m=None if self.min_cone > 1.0e9 else self.min_cone,
            peak_supply_kN=self.peak_pressure,
            peak_group_kN=self.peak_group,
            torque_Nm=high("requested_torque_Nm"),
            rate_deg_s=high("peak_rate_deg_s"),
            H_error_Nms=high("H_error_Nms"),
            P_error_Ns=high("P_error_Ns"),
            energy_error_J=high("energy_error_J"),
            peak_joint_kW=high("stage_peak_power_W") / 1000.0,
            max_speed_m_s=max(lengths(x.data["com_vel"]).max() for x in self.runs),
            target_m=np.asarray(position).tolist(),
            goal=list(quaternion(goal)),
            initial_com=self.center.tolist(),
            mass_kg=self.rig.mass,
        )
        s["arrived"] = bool(
            max(at.max(), rate.max(), s["joint_drift_deg"]) <= DEFLECTION
            and (not pointing or peak <= DEFLECTION)
            and (not stop or (s["hold_position_m"] <= RANGE_M and s["hold_velocity_m_s"] <= V_STOP))
        )
        if strict and not s["arrived"]:
            raise AssertionError(
                f"Failed hold: {at.max()}° {rate.max()}°/s {lengths(miss).max()} m {lengths(v).max()} m/s"
            )
        self.stats = s
        return self


def turn_plan(rig, q, goal):
    """Split the principal rotation when a single closed loop is too large.

    A loop starts and ends at rest at the same shape. In zero external
    torque its net orientation change right-multiplies the incoming attitude.
    Consequently N equal rotations about one axis compound exactly on SO(3).
    No physical state is reset at a join.
    """
    rv = goal.as_rotvec()
    minimum = 1 if np.linalg.norm(rv) <= np.deg2rad(120.0) else 2
    conn = Connection(rig.m)
    for cycles in (1, 2, 3, 4, 6, 8):
        if cycles < minimum:
            continue
        relative = goal if cycles == 1 else Rotation.from_rotvec(rv / cycles)
        z = Geometric(conn, q, relative, finish=q, controls=6)
        for seed in range(4):
            try:
                return z.feasible(index=seed), cycles
            except ValueError:
                pass
    raise ValueError("没有找到符合间隙要求的关节回环，请更换准备姿势。")


def move(
    name="rapid",
    mount="arm",
    vector=(0.0, -0.2, 0.0),
    *,
    warm=False,
    start=None,
    goal=None,
    turn=None,
    after=False,
    weights=SPEED,
    resolution=1,
):
    """Coast through a closed AMBAC turn, brake along the new body-axis direction."""
    delta = np.asarray(vector, float)
    n = unit(delta)
    dist = np.linalg.norm(delta)
    rig, supply = make(mount)
    q, prep = stance(rig, name)
    if name not in READY_OPTIONS and not warm:
        raise ValueError("该对照仅适用于已摆好姿势的起点。")
    if warm:
        prep = None
    ready = HOME if prep is not None else q
    flight = Flight(rig, supply, ready, start, resolution)
    if prep is not None:
        info = prep.timing()
        t = retime(info["seconds"], info["work_kJ"], weights)
        flight.phase("prepare", t, curve=prep.trajectory)
    initial = flight.start
    final = initial if goal is None else goal
    reorient = (initial.inv() * final).magnitude() > 1.0e-10
    turning = 0.0
    cycles = 0
    if reorient:
        if turn is None:
            turn, cycles = turn_plan(rig, q, initial.inv() * final)
        else:
            cycles = 1
        if ((turn.relative**cycles).inv() * initial.inv() * final).magnitude() > 1.0e-6 or np.max(
            abs(turn.end - q)
        ) > 1.0e-7:
            raise ValueError("Incompatible turn")
        turning = turn.duration()
        if after:
            turning = weights.period(turn.timing, turning)
        turning *= cycles
        flight.turn = turn
    lp = rig.geometry(q, extra=GUARD).allocator(supply)
    brake_frame = initial if after else final
    u = list(burn_options(lp, initial.inv().apply(n), weights))
    z = list(burn_options(lp, brake_frame.inv().apply(-n), weights))
    inside = reorient and not after
    task = schedule(
        dist,
        rig.mass,
        u,
        z,
        mandatory_coast=turning if inside else 0.0,
        # Each loop takes T/N. Summing N instances of W_unit/(T/N)^2
        # gives N^3 W_unit/T^2 for the full coast duration T.
        turn_work=cycles**3 * turn.timing["work"] if inside else 0.0,
        weights=weights,
    )
    if inside:
        turning = task.coast_s

    def rotate():
        period = turning / cycles
        steps = None if cycles == 1 else resolution * max(1280, int(np.ceil(320 * period)))
        for index in range(cycles):
            flight.phase("turn", period, curve=turn.samples, steps=steps)
            stage = flight.stages[-1]
            stage["cycle"] = index + 1
            wanted = initial * (turn.relative ** (index + 1))
            stage["cycle_error_deg"] = angle(wanted, flight.d.qpos[3:7])
            stage["closure_deg"] = np.rad2deg(abs(flight.d.qpos[7:] - q).max())
            if max(stage["cycle_error_deg"], stage["closure_deg"]) > DEFLECTION:
                raise AssertionError("Closed loop missed its endpoint")

    flight.phase("push", task.push_s, levels=task.push)
    if reorient and not after:
        rotate()
    flight.phase("coast", task.coast_s - (0.0 if after else turning))
    flight.phase("brake", task.brake_s, levels=task.brake)
    if reorient and after:
        rotate()
    flight.finish(final, delta, pointing=not reorient)
    s = flight.stats
    if abs(task.fuel_kg - s["fuel_kg"]) > 1.0e-5:
        raise AssertionError("Fuel mismatch")
    s.update(
        stance=name,
        mount=mount,
        warm=warm,
        kind="after" if reorient and after else "coast_turn" if reorient else "fixed",
        burn=asdict(task),
        weights=asdict(weights),
        turn_s=turning,
        cycles=cycles,
        rotation_deg=float(np.rad2deg((initial.inv() * final).magnitude())),
        goal_zyx=angles(final),
        prep_s=flight.stages[0]["duration_s"] if prep is not None else 0.0,
        cost=weights.loss(s["fuel_kg"], s["work_kJ"] * 1000, s["total_s"]),
    )
    return flight


def pulse(trim=True, *, resolution=1):
    """Same initial lateral force for 1 s, followed by unpowered free flight.

    With only the starboard valve there is also a vertical force, a moment
    and, once the body rotates, a change in the inertial force direction.
    """
    rig, supply = make("arm")
    flight = Flight(rig, supply, HOME, resolution=resolution)
    g = rig.geometry(HOME, extra=GUARD)
    u = np.zeros(len(rig.bank.ports))
    u[-1] = 1.0
    want = np.array([0.0, g.force[1, -1], 0.0])
    if trim:
        u = g.allocator(supply).solve(np.r_[want, ZERO])
    flight.phase("balanced" if trim else "unbalanced", 1.0, levels=u, check_motion=not trim)
    v = want * 1.0e3 / rig.mass
    flight.finish(Rotation.identity(), 0.5 * v, expected_velocity=v, strict=trim)
    flight.stats.update(
        stance="home",
        mount="arm",
        kind="balanced" if trim else "unbalanced",
        warm=True,
        prep_s=0.0,
        target_velocity=v.tolist(),
        force_body_kN=(g.force @ u).tolist(),
        moment_body_kNm=(g.moment @ u).tolist(),
    )
    return flight


def measured(flight):
    """Each switching instant belongs to the new valve command, not the old one."""
    m = flight.rig.m
    cuts = []
    integral = np.zeros(10)
    keys = (
        "t",
        "qpos",
        "qvel",
        "tau",
        "com",
        "com_vel",
        "H",
        "jet_position",
        "jet_force",
        "integral",
        "power",
    )
    for i, (stage, run) in enumerate(zip(flight.stages, flight.runs, strict=True)):
        a = run.data
        if (
            i
            and max(abs(a[k][0] - flight.runs[i - 1].data[k][-1]).max() for k in ("qpos", "qvel"))
            > 1.0e-10
        ):
            raise AssertionError("State jump")
        segment = {k: a[k][:-1] for k in keys}
        segment["t"] = segment["t"] + stage["start_s"]
        segment["integral"] = segment["integral"] + integral
        integral += a["integral"][-1]
        cuts.append(segment)
    h = flight.hold
    last = {k: np.zeros((len(h), *v.shape[1:])) for k, v in cuts[0].items()}
    last["t"] = h[:, 0] + flight.stats["total_s"]
    last["qpos"] = h[:, 1 : m.nq + 1]
    last["qvel"] = h[:, 1 + m.nq : -6]
    last["integral"][:] = integral
    last["com"] = h[:, -6:-3]
    last["com_vel"] = h[:, -3:]
    d = mj.MjData(m)
    for j, row in enumerate(last["qpos"]):
        d.qpos[:] = row
        d.qvel[:] = last["qvel"][j]
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_subtreeVel(m, d)
        last["jet_position"][j] = d.site_xpos[flight.rig.bank.sites].ravel()
        last["H"][j] = d.subtree_angmom[1]
    cuts.append(last)
    data = {k: np.concatenate([a[k] for a in cuts]) for k in keys}
    data["stage"] = np.concatenate([np.full(len(a["t"]), i, dtype=np.uint8) for i, a in enumerate(cuts)])
    if np.any(np.diff(data["t"]) <= 0):
        raise AssertionError("Non-monotone clock")
    rec = dict(
        stats=flight.stats,
        stages=flight.stages,
        layout=dict(rcs=True, collar=flight.rig.bank.collar, carry=flight.rig.layout.carry),
        goal=flight.stats["goal"],
    )
    if hasattr(flight, "turn"):
        rec["turn"] = asdict(flight.turn)
    if hasattr(flight, "sweep"):
        rec["sweep"] = flight.sweep.log
    if hasattr(flight, "feedback"):
        rec["controller"] = flight.feedback
    if hasattr(flight, "curve_reference"):
        ref = flight.curve_reference
        before = sum(len(a["t"]) for a in cuts[:-2])
        tmp = np.vstack(
            [np.repeat(ref[:1], before, axis=0), ref[:-1], np.repeat(ref[-1:], len(h), axis=0)]
        )
        tmp[:, 13] = lengths(data["com"] - flight.center - tmp[:, :3])
        tmp[:, 14] = np.rad2deg(
            (rotation(tmp[:, 6:10]).inv() * rotation(data["qpos"][:, 3:7])).magnitude()
        )
        data["reference"] = tmp
    return rec, data


def playback(rec, data):
    from .origin_data import rows

    rig, _ = make(rec["stats"]["mount"])
    T = data["t"]
    f = data["jet_force"].reshape(len(T), -1, 3)
    u = lengths(f) * 0.001
    torque = np.cross(data["jet_position"].reshape(f.shape) - data["com"][:, None, :], f).sum(1) * 0.001
    # Keep both sides of every valve switch for zero-order hold during replay.
    jumps = np.where((abs(np.diff(u, axis=0)).max(axis=1) > 1.0e-7) | (np.diff(data["stage"]) != 0))[0]
    jump = np.unique(np.r_[jumps, jumps + 1])
    sample = np.searchsorted(T, np.arange(0, T[-1], max(0.04, T[-1] / 400))).clip(0, len(T) - 1)
    idx = np.unique(np.r_[sample, jump, len(T) - 1])
    state = np.array(
        rows(
            rig.m,
            T[idx],
            data["qpos"][idx],
            data["qvel"][idx],
            integral=data["integral"][idx],
            power=data["power"][idx],
            count=len(idx),
        )
    )
    mass = np.full(len(idx), rig.mass)
    state[:, 4:8] = data["qpos"][idx, 3:7]
    state[:, 32:35] = data["com"][idx]
    state[:, 43:55] = f[idx, :24].reshape(len(idx), 4, 6, 3).sum(2).reshape(len(idx), 12)
    # Interlock, missing, switched off, obstructed, available.
    s = rec["stats"]
    g = rig.geometry(data["qpos"][-1, 7:], extra=GUARD)
    status = np.tile(g.clear[-2:].astype(int), (len(idx), 1))
    for j, k in enumerate(idx):
        if data["stage"][k] < len(rec["stages"]):
            kind = rec["stages"][data["stage"][k]]["phase"]
            if kind == "unfold":
                tick = min(len(rec["sweep"]) - 1, int(np.floor(T[k] / s["tick_s"] + 1.0e-6)))
                status[j] = rec["sweep"][tick]["clear"][-2:]
            elif kind in ("prepare", "turn"):
                status[j] = -3
        if s["mount"] == "off":
            status[j] = -1
        if s["mount"] in ("no_left", "no_right"):
            status[j, int(s["mount"] == "no_right")] = -2
        if s.get("fault") and T[k] >= s["fault_s"] - 1.0e-7:
            status[j, 0] = -2
    frames = np.column_stack(
        [state, data["com_vel"][idx], mass, u[idx], f[idx].sum(1) * 0.001, torque[idx], status]
    )
    if "reference" in data:
        frames = np.column_stack([frames, data["reference"][idx]])
    return dict(
        **{k: rec[k] for k in ("stats", "stages", "layout", "goal")}, frames=np.round(frames, 8).tolist()
    )


def save(flight, directory, name="omni_custom", html=False):
    rec, data = measured(flight)
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    write_json(directory / (name + ".json"), rec)
    np.savez_compressed(directory / (name + ".npz"), **data)
    if html:
        from scripts.origin_report import custom

        custom(directory / "index.html", {name: playback(rec, data)}, mode="omni")


def plan(name, mount, delta, *, warm, start=None, goal=None, weights=SPEED, mode="coast"):
    """Use one goal convention for the CLI and the local browser."""
    if mode == "servo":
        from .omni_feedback import guided

        if weights != SPEED:
            raise ValueError("同步反馈使用固定的加速曲线与推力余量，不能同时指定损失权重。")
        initial = Rotation.identity() if start is None else start
        relative = initial.inv() * goal if goal is not None else Rotation.identity()
        unit(delta)
        flight = guided(name, delta, relative, start=initial, mount=mount, warm=warm)
        s = flight.stats
        s.update(
            weights=asdict(weights), cost=weights.loss(s["fuel_kg"], s["work_kJ"] * 1000, s["total_s"])
        )
        return flight
    if mode not in ("coast", "after"):
        raise ValueError("未知的机动方案。")
    return move(
        name, mount, delta, warm=warm, start=start, goal=goal, weights=weights, after=mode == "after"
    )


def web(params):
    name = params.get("pose", "rapid")
    mount = params.get("mount", "arm")
    delta = np.asarray(params["offset"], float)
    if (
        name not in STANCES
        or mount not in MOUNT
        or delta.shape != (3,)
        or not 0.009999 < lengths(delta) < 3.000001
    ):
        raise ValueError("请选择有效的姿势、安装方式和 1 到 300 厘米的位移。")
    warm = params.get("warm", False)
    if not isinstance(warm, bool):
        raise ValueError("请指定是否已经准备就绪。")
    weights = Weights(1, 1, 1) if params.get("balanced") else SPEED
    goal = orientation(params["goal"]) if params.get("goal") is not None else None
    mode = params.get("mode", "coast")
    f = plan(name, mount, delta, warm=warm, goal=goal, weights=weights, mode=mode)
    return playback(*measured(f))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--pose", choices=STANCES, default="rapid")
    p.add_argument("--mount", choices=MOUNT, default="arm")
    p.add_argument(
        "--offset", type=float, nargs=3, default=(0.0, -0.20, 0.0), help="world COM displacement in m"
    )
    p.add_argument(
        "--start", type=float, nargs="+", default=(0.0, 0.0, 0.0), help="ZYX degrees or wxyz quaternion"
    )
    p.add_argument("--goal", type=float, nargs="+", help="absolute final ZYX degrees or wxyz quaternion")
    p.add_argument("--warm", action="store_true", help="the prescribed stance is already set")
    control = p.add_mutually_exclusive_group()
    control.add_argument(
        "--servo",
        action="store_true",
        help="simultaneous 25 Hz closed-loop RCS tracking with a fixed stance after preparation",
    )
    control.add_argument(
        "--after", action="store_true", help="wait until after braking to perform the AMBAC turn"
    )
    p.add_argument(
        "--weights", type=float, nargs=3, metavar=("FUEL", "WORK", "TIME"), default=(0.0, 0.0, 1.0)
    )
    p.add_argument("--out", type=Path, default=RESULTS / "custom" / "omni")
    p.add_argument("--html", action="store_true")
    args = p.parse_args()
    try:
        f = plan(
            args.pose,
            args.mount,
            args.offset,
            warm=args.warm,
            start=orientation(args.start),
            goal=orientation(args.goal) if args.goal else None,
            mode="after" if args.after else "servo" if args.servo else "coast",
            weights=Weights(*args.weights),
        )
    except ValueError as exc:
        p.error(str(exc))
    save(f, args.out, html=args.html)
    s = f.stats
    print(f"{s['total_s']:.4f} s, {s['fuel_kg']:.4f} kg, {s['work_kJ']:.4f} kJ, J={s['cost']:.5f}")
    print(f"Free drift: {s['hold_position_m']:.3g} m, {s['hold_error_deg']:.3g} deg")
    print(args.out)


if __name__ == "__main__":
    main()
