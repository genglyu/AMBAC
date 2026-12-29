"""Joint capture and candidate trajectories shared by prediction and authorized execution."""

from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation

from ..common import D2R
from ..flight import PERIOD, flight
from ..morph_turn import DiscreteTurn
from ..path import Ref
from ..profile_attitude import joint_plan
from ..recovery import Recovery
from ..slew import CAP, Inverse, Stroke, step
from .model import ZERO, NoSolution, Snapshot, cycle_vector, performance

FREQ = 6


class Catch:
    """Cubic velocity taper with zero acceleration at both ends.

    The base is not driven. Its actual motion and angular momentum are measured
    from MuJoCo and passed on. Each moving axis has its own braking time.
    """

    def __init__(self, x, intervals):
        self.x = x
        self.interval = intervals
        self.T = float(intervals.max())

    def sample(self, t, T):
        x = self.x
        u = np.minimum(t[:, None] / self.interval, 1.0)
        q = x.q + self.interval * x.dq * (u - u**3 + 0.5 * u**4)
        dq = x.dq * (1 - 3 * u**2 + 2 * u**3)
        ddq = x.dq * (6 * u**2 - 6 * u) / self.interval
        zeros = np.zeros((len(t), 3))
        return Ref(
            x.com + t[:, None] * x.v,
            x.v + zeros,
            zeros,
            x.R * Rotation.from_rotvec(t[:, None] * x.w),
            x.w + zeros,
            zeros,
            q,
            dq,
            ddq,
        )


@dataclass
class Checkpoint:
    start: Snapshot
    x: Snapshot
    z: dict | None
    stats: dict
    intervals: np.ndarray | None

    @property
    def T(self):
        return self.stats["total_s"]


def capture(craft, rig, start, *, intervals=None, res=FREQ, execution=None):
    if intervals is None and np.max(abs(start.dq), initial=0.0) < 1e-10:
        return Checkpoint(
            start,
            start,
            None,
            dict(
                total_s=0.0,
                work_kJ=0.0,
                torque_frac=0.0,
                speed_frac=0.0,
                P_error_Ns=0.0,
                H_error_Nms=0.0,
                energy_error_J=0.0,
            ),
            None,
        )
    lo, hi = rig.range
    if intervals is None:
        # Joint travels 0.5 * dq0 * braking time. Leave a small numerical guard
        # and shorten only the axes at risk of running out of stroke.
        space = np.where(start.dq >= 0, hi - start.q, start.q - lo)
        longest = np.divide(
            1.99 * space, abs(start.dq), out=np.full(len(lo), 10.0), where=abs(start.dq) > 1e-12
        )
        if np.any(longest < PERIOD):
            raise NoSolution("capture: joint limit reached in less than one control tick")
        attempts = [
            np.minimum(n, np.floor(longest / PERIOD)) * PERIOD
            for n in (2, 3, 5, 8, 13, 20, 32, 48, 80, 120, 1)
        ]
    else:
        attempts = [intervals]
    failures = []
    for span in attempts:
        plan = Catch(start, span)
        try:
            z, s = flight(
                rig,
                plan,
                plan.T,
                resolution=res,
                settle=0,
                coast=0,
                passive=True,
                preload=start.load,
                execution=execution,
            )
            end = Snapshot.last(z)
            if z["u"].any() or np.max(abs(end.dq), initial=0.0) > 2e-6:
                raise ArithmeticError("residual joint motion")
            if max(s["P_error_Ns"], s["H_error_Nms"]) > 0.002:
                raise ArithmeticError("momentum balance")
            if not craft.audit(z["qpos"][:, 7:], False)["passed"]:
                raise ArithmeticError("self-contact")
            return Checkpoint(start, end, z, s, span.copy())
        except (ArithmeticError, AssertionError) as err:
            if isinstance(err, AssertionError) and str(err) != "Hardware limit":
                raise
            failures.append(str(err))
    raise NoSolution("capture: no verified braking profile (" + ", ".join(sorted(set(failures))) + ")")


def inverse(craft, rig, q):
    if not len(q):
        return None
    cap = CAP if len(craft.measured) == 20 else np.full(len(craft.measured), 75.0 * D2R)
    return Inverse(rig, learned=False, q0=q, cap=cap[craft.mask])


def direct(craft, inv, vec):
    """One shape change, conditioned on the current posture. No neural
    prediction from the old neutral pose is reused for a damaged plant.
    """
    if inv is None or len(inv.q0) < 3:
        raise NoSolution("Too few free axes for a general single stroke")
    if np.linalg.norm(vec) < 3.1 * D2R:
        try:
            delta = inv.correct(vec, inv.K @ vec, n=64)[0]
            craft.plant.clearance(inv.q0 + np.linspace(0, 1, 81)[:, None] * delta)
            return delta
        except ArithmeticError:
            pass
    delta = inv.optimize(vec, n=14)[0]
    delta = inv.correct(vec, delta, n=96)[0]
    craft.plant.clearance(inv.q0 + np.linspace(0, 1, 121)[:, None] * delta)
    return delta


class Oriented:
    """Place a relative SO(3) path in the measured inertial frame."""

    def __init__(self, path, start, origin):
        self.path = path
        self.start = start
        self.origin = origin

    def sample(self, t, T):
        ref = self.path.sample(t, T)
        return replace(ref, R=self.start * ref.R, p=ref.p + self.origin)


class Shape:
    """Optional simultaneous change of shape during pointing."""

    def __init__(self, path, delta, start, duration):
        self.path = path
        self.delta = delta
        self.start = start
        self.duration = duration

    def sample(self, t, T):
        ref = self.path.sample(t, T)
        s, v, a = step(np.clip((t[:, None] - self.start) / self.duration, 0.0, 1.0))
        return replace(
            ref,
            q=ref.q + s * self.delta,
            dq=v * self.delta / self.duration,
            ddq=a * self.delta / self.duration**2,
        )


@dataclass
class Candidate:
    name: str
    rig: object
    path: object
    T: float
    settle: float
    passive: bool
    res: int
    detail: dict


def passive_candidate(req, checkpoint, rig, inv, *, loop=False):
    x = checkpoint.x
    rotation_error = x.R.inv() * req.target
    vec = rotation_error.as_rotvec()
    if np.linalg.norm(vec) < 1e-7:
        base = DiscreteTurn(x.q, ZERO)
        duration = 2 * PERIOD
        kind = "hold"
    elif loop:
        from copy import copy

        p = copy(req.craft.plant)
        p.q = x.q
        if inv is None or len(x.q) < 3:
            raise NoSolution("Insufficient free axes for this search")
        base = joint_plan(p, inv, vec, not req.closed)
        duration = base.T
        kind = "loop"
    else:
        delta = direct(req.craft, inv, vec)
        base = Stroke(rig, inv.conn, [delta], rotation_error, q0=x.q)
        duration = base.T
        kind = "single"
    return Candidate(
        "ambac-" + kind,
        rig,
        Oriented(base, x.R, x.com),
        duration,
        0.0,
        True,
        12 if rig.key == "zeong" else FREQ,
        dict(stroke=kind),
    )


def separated_candidate(req, checkpoint, rig, inv):
    """Retry a rejected passive path with explicit clearance constraints."""
    from ..contact_path import search

    if not rig.m.npair or inv is None or len(inv.q0) < 3:
        raise NoSolution("No contact search on this topology")
    x = checkpoint.x
    vec = (x.R.inv() * req.target).as_rotvec()
    base, detail = search(req.craft.plant, inv, vec, not req.closed)
    return Candidate(
        "ambac-separated",
        rig,
        Oriented(base, x.R, x.com),
        base.T,
        0.0,
        True,
        12 if rig.key == "zeong" else FREQ,
        dict(stroke="separated", **detail),
    )


def powered_candidate(
    req, checkpoint, rig, inv, *, parallel=True, gain=0.0, dilation=1.0, reference=None
):
    x = checkpoint.x
    if not rig.usable.any():
        raise NoSolution("No surviving enabled jets")
    if reference is not None:
        spin = True
        d, a, b = [
            round(np.ceil((t * dilation - 1e-10) / PERIOD) * PERIOD, 8)
            for t in (reference.despin, reference.align, reference.brake)
        ]
        raw = Recovery(x.q, d, a, b, parallel, omega=x.w, velocity=x.v, initial=x.R, target=req.target)
        path = Oriented(raw, Rotation.identity(), x.com)
        T = raw.T
        vec = raw.turn.rv
        settle = 1.6
        note = dict(despin_s=d, align_s=a, brake_s=b, brake_start_s=raw.at)
    else:
        spin = False
        vec = (x.R.inv() * req.target).as_rotvec()
        raw = DiscreteTurn(x.q, vec)
        path = Oriented(raw, x.R, x.com)
        _, v, acc = step(np.linspace(0, 1, 49))
        peak = max(
            rig.allocate(rig.at(x.q, omega=w * vec, alpha=alpha * vec), peak=True)[1]
            for w, alpha in zip(v, acc, strict=True)
        )
        ticks = max(4, int(np.ceil(np.sqrt(peak / 0.80) / PERIOD)) + 1)
        T = PERIOD * int(np.ceil(ticks * dilation))
        settle = 0.0
        d, a = 0.0, T
        note = dict(align_s=T)
    if gain:
        if inv is None:
            raise NoSolution("No free joints")
        delta = np.clip(inv.K @ vec, inv.lo, inv.hi) * gain
        if np.max(abs(delta), initial=0.0) < 1.0e-8:
            raise NoSolution("No admissible shape stroke")
        scan = x.q + np.linspace(0, 1, 181)[:, None] * delta
        rig = req.craft.vehicle(req.supply, q=x.q, scan=scan)
        path = Shape(path, delta, d, a)
        note.update(gain=gain, delta_deg=(delta / D2R).tolist())
    prefix = "assist" if gain else "jets"
    kind = ("parallel" if parallel else "serial") if spin else "slew"
    return Candidate(f"{prefix}-{kind}-{gain:g}", rig, path, T, settle, False, 2, note)


def evaluate(req, checkpoint, candidate, *, fine=False, execution=None):
    x = checkpoint.x
    p = candidate
    rig = p.rig
    try:
        z, s = flight(
            rig,
            p.path,
            p.T,
            resolution=p.res * (2 if fine else 1),
            settle=p.settle,
            passive=p.passive,
            preload=x.load,
            reserve=0.92,
            execution=execution,
        )
    except AssertionError as err:
        if str(err) == "Hardware limit":
            raise NoSolution("Torque, speed or valve limit") from err
        raise
    if not np.array_equal(z["qpos"][0], x.pos) or not np.array_equal(z["qvel"][0], x.vel):
        raise AssertionError("State reset between phases")
    if p.passive and z["u"].any():
        raise AssertionError("Uncommanded thrust")
    if p.name == "ambac-spline" and s["reserve"] < max(0.01, req.bounds.get("min_margin", 0)) - 1e-6:
        raise NoSolution("Spline joint margin below the required reserve")
    coast = np.searchsorted(z["t"], s["total_s"] - 1e-9)
    target_error = float(
        (req.target.inv() * Rotation.from_quat(z["qpos"][coast:, 3:7], scalar_first=True))
        .magnitude()
        .max()
        / D2R
    )
    if not s["hold_pass"] or target_error > 0.001:
        raise NoSolution("Free coast exceeded tolerance")
    # FCL checks the actual poses, with failed geometry removed. The interval
    # endpoints both count when a valve closes at the next control tick.
    enabled = z["u"] > 1.0e-7
    enabled[1:] |= enabled[:-1].copy()
    if not req.craft.audit(z["qpos"][:, 7:], enabled)["passed"]:
        raise NoSolution("Geometry or plume overlap")
    if req.closed:
        start_check = coast if p.name == "ambac-spline" else -1
        if np.max(abs(z["qpos"][start_check:, 7:] - x.q), initial=0.0) > 0.001 * D2R:
            raise NoSolution("Requested post-capture posture not restored")
    if req.cycles > 1:
        indices = np.rint(np.arange(1, req.cycles) * coast / req.cycles).astype(int)
        intended = x.R * Rotation.from_rotvec(
            np.arange(1, req.cycles)[:, None] * cycle_vector(x.R.inv() * req.target, req.cycles)
        )
        actual = Rotation.from_quat(z["qpos"][indices, 3:7], scalar_first=True)
        if (
            np.max(abs(z["qpos"][indices, 7:] - x.q), initial=0.0) > 0.001 * D2R
            or np.max((intended.inv() * actual).magnitude()) > 0.001 * D2R
            or np.max(np.linalg.norm(z["qvel"][indices, 3:6], axis=1)) > 0.001 * D2R
        ):
            raise NoSolution("Inaccurate cycle boundary")
    capture_stats = checkpoint.stats
    start = checkpoint.start
    t = checkpoint.T + s["total_s"]
    final = Snapshot.last(z)
    P = rig.mass * (final.v - start.v) - z["integrals"][-1, :3]
    H = final.H - start.H - z["integrals"][-1, 3:6]
    balance = max(s["P_error_Ns"], s["H_error_Nms"], np.linalg.norm(P), np.linalg.norm(H))
    if balance > 0.002:
        raise NoSolution("Momentum integration residual")
    W = capture_stats["work_kJ"] + s["work_kJ"]
    D = float(np.linalg.norm(z["com"][: coast + 1] - req.position, axis=1).max())
    if checkpoint.z is not None:
        D = max(D, float(np.linalg.norm(checkpoint.z["com"] - req.position, axis=1).max()))
    fuels = s["fuel_kg"]
    metrics, score = performance(req, rig, final, t, fuels, W, D, peak_power_kW=s["peak_power_kW"])
    return dict(
        name=p.name,
        score=float(score),
        **metrics,
        **p.detail,
        **(dict(path_margin=s["reserve"]) if p.name == "ambac-spline" else {}),
        capture_s=checkpoint.T,
        route_s=p.T,
        settle_s=p.settle,
        step_s=s["step_s"],
        coast_s=s["drift_s"],
        target_error_deg=target_error,
        velocity_error_m_s=s["hold_speed_m_s"],
        hold_rate_deg_s=s["hold_rate_deg_s"],
        joint_drift_deg=s["joint_drift_deg"],
        hold_error_m=s["hold_error_m"],
        peak_jet=s["jet_frac"],
        peak_torque=max(s["torque_frac"], capture_stats["torque_frac"]),
        peak_rate=max(s["speed_frac"], capture_stats["speed_frac"]),
        max_P_error_Ns=float(max(s["P_error_Ns"], capture_stats["P_error_Ns"], np.linalg.norm(P))),
        max_H_error_Nms=float(max(s["H_error_Nms"], capture_stats["H_error_Nms"], np.linalg.norm(H))),
        position_end_m=(z["com"][coast] + req.cruise * t).tolist(),
        blocked=list(rig.blocked),
        fuel_by_group=s["by_group"],
    ), z


def join_series(req, check, z):
    """Keep the unique controller sample at the splice and transform back
    out of the target velocity frame. Preserve the measured joint rates.
    """
    series = {}
    for key in (
        "t",
        "qpos",
        "qvel",
        "com",
        "velocity",
        "u",
        "tau",
        "H",
        "integrals",
        "force",
        "moment",
        "energy",
    ):
        data = z[key].copy()
        if check.z is not None:
            prefix = check.z[key]
            if key in ("t", "integrals"):
                data += prefix[-1]
            data = np.concatenate((prefix[:-1], data), axis=0)
        series[key] = data
    shift = series["t"][:, None] * req.cruise
    # Transform work and kinetic energy consistently with the world-frame
    # velocities, including when two manoeuvres share a cruising velocity.
    series["integrals"][:, 8] += series["integrals"][:, :3] @ req.cruise
    series["energy"] = series["energy"][:, 0] + req.craft.plant.gross * (
        series["velocity"] @ req.cruise + 0.5 * req.cruise @ req.cruise
    )
    series["qpos"][:, :3] += shift
    series["com"] += shift
    series["qvel"][:, :3] += req.cruise
    series["velocity"] += req.cruise
    if req.search == "spline" and req.nozzle_axes is not None:
        # All valves are shut. Carry the local axes through untouched, including
        # a non-neutral starting direction, without commanding the gimbals.
        if np.any(series["u"]):
            raise AssertionError("Spline route attempted thrust")
        axes = np.asarray(list(req.nozzle_axes.values()))
        count = len(series["t"])
        series["gimbal"] = np.broadcast_to(axes, (count, *axes.shape)).copy()
        series["steer_deploy"] = np.full(count, req.rear_deploy, dtype=bool)
    if not np.all(np.diff(series["t"]) > 0):
        raise AssertionError("Duplicate servo tick")
    return series
