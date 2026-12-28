"""Continuous six-axis slews through a 3-D path, with phase-speed planning.

Reference coordinates include a rotating frame. Angular rates are physical
body rates, not the three Euler derivatives. A positive B-spline represents
x(s) = (ds/dt)^2. Wrench constraints are affine in x and x'/2.
"""

import argparse
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.integrate import cumulative_simpson
from scipy.interpolate import BSpline, CubicSpline, make_interp_spline
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from .experiment import RESULTS
from .omni import READY_OPTIONS, Flight, save
from .omni_coupled import hull
from .omni_feedback import PERIOD, Pilot
from .omni_map import GUARD, MOUNT, STANCES, make, stance
from .soles import HOME
from .spatial import Connection, rotation
from .spatial_export import angles
from .verniers import Supply

# Fixed inertial coordinates, centimetres and intrinsic ZYX degrees.
GATES = [
    [0, 0, 0, 0, 0, 0],
    [14, -20, 8, 6, -3, 2],
    [30, 3, 18, -5, 1, 4],
    [16, 23, 9, -8, 5, -2],
    [-8, 4, -9, 2, -1, -4],
    [-2, -22, 6, 8, -5, 3],
]


class Curve:
    """Interpolate position and orientation with zero end speeds and accelerations."""

    def __init__(self, gates=GATES):
        data = np.asarray(gates, float)
        if (
            data.ndim != 2
            or data.shape[1] != 6
            or len(data) < 3
            or not np.isfinite(data).all()
            or np.any(data[0])
            or not np.any(data[:, :3])
        ):
            raise ValueError("Expected finite [x,y,z,yaw,pitch,roll] gates from the origin")
        self.gates = data
        self.nodes = np.linspace(0.0, 1.0, len(data))
        values = np.column_stack((data[:, :3] * 0.01, np.deg2rad(data[:, 3:])))
        rest = [(1, np.zeros(6)), (2, np.zeros(6))]
        self.spline = make_interp_spline(self.nodes, values, k=5, bc_type=(rest, rest))

    def geometry(self, s):
        p, v, a = (self.spline(s, i) for i in range(3))
        R = Rotation.from_euler("ZYX", p[..., 3:])
        # Columns are the Z, Y, X rotation axes expressed in the current body.
        b, c = p[..., 4], p[..., 5]
        db, dc = v[..., 4], v[..., 5]
        sb, cb, sc, cc = np.sin(b), np.cos(b), np.sin(c), np.cos(c)
        zero = np.zeros_like(b)
        yaw = np.stack([-sb, sc * cb, cc * cb], axis=-1)
        pitch = np.stack([zero, cc, -sc], axis=-1)
        roll = np.stack([zero + 1, zero, zero], axis=-1)
        axes = np.stack([yaw, pitch, roll], axis=-1)
        dyaw = np.stack([-cb * db, cc * cb * dc - sc * sb * db, -sc * cb * dc - cc * sb * db], axis=-1)
        dpitch = np.stack([zero, -sc * dc, -cc * dc], axis=-1)
        w = (axes @ v[..., 3:, None])[..., 0]
        dw = (axes @ a[..., 3:, None])[..., 0] + dyaw * v[..., 3, None] + dpitch * db[..., None]
        return p[..., :3], v[..., :3], a[..., :3], R, w, dw

    def loads(self, s, mass, inertia):
        """Body wrench in kN and kN m is C(s)*x(s)+D(s)*x'(s)."""
        _, v, a, R, w, dw = self.geometry(s)
        C = np.concatenate(
            [mass * R.inv().apply(a), dw @ inertia.T + np.cross(w, w @ inertia.T)], axis=-1
        )
        D = np.concatenate([mass * R.inv().apply(v), w @ inertia.T], axis=-1)
        return C * 0.001, D * 0.0005


def basis(n):
    return BSpline(np.r_[np.zeros(3), np.linspace(0.0, 1.0, n - 2), np.ones(3)], np.eye(n), 3)


def tune(s, a, b, count):
    """Convex collocation with constraint generation, normalized for conditioning."""
    space = basis(count)
    P, V = space(s), space(s, 1)
    # Stable positive quadrature for the time objective.
    z = space(np.linspace(0.0, 1.0, 801))
    weights = np.ones(len(z))
    weights[[0, -1]] = 0.5
    weights /= weights.sum()

    def obj(c):
        u = z @ c
        return weights @ u**-0.5, (-0.5 * weights * u**-1.5) @ z

    active = set()
    c = np.ones(count)
    for step in range(40):
        loads = a * (P @ c)[:, None] + b * (V @ c)[:, None]
        idx = loads.argmax(1)
        rows = np.arange(len(idx))
        if step and loads[rows, idx].max() < 1.0 + 2e-7:
            return c
        add = rows if not step else rows[loads[rows, idx] > 1.0 + 1e-7]
        active.update(zip(add, idx[add], strict=True))
        i, j = np.array(sorted(active)).T
        A = a[i, j, None] * P[i] + b[i, j, None] * V[i]
        res = minimize(
            obj,
            c,
            method="SLSQP",
            jac=True,
            bounds=[(0.02, 24.0)] * count,
            constraints={"type": "ineq", "fun": lambda v, A=A: 1.0 - A @ v, "jac": lambda v, A=A: -A},
            options=dict(ftol=5.0e-10, maxiter=200),
        )
        if not res.success:
            raise ArithmeticError(res.message)
        c = res.x
    raise ArithmeticError("Unresolved speed constraints")


@dataclass
class Pace:
    coeff: np.ndarray
    duration: float
    uniform: float
    peak: float
    s_at_t: CubicSpline
    t_at_s: CubicSpline

    def sample(self, t):
        """Time and phase must reflect the rounded 40 ms end instant."""
        t = np.clip(t, 0.0, self.duration)
        s = np.clip(self.s_at_t(t), 0.0, 1.0)
        return s, self.s_at_t(t, 1), self.s_at_t(t, 2)


def clock(curve, mass, inertia, facets, *, optimized=True, seconds=None, margin=0.2, count=18):
    if not 0.0 <= margin < 1.0 or count < 4:
        raise ValueError("Invalid curve timing")
    s = np.linspace(0.0, 1.0, 501)
    c, d = curve.loads(s, mass, inertia)
    a, b = c @ facets.T, d @ facets.T
    scale = float(a.max())
    if scale <= 0.0:
        raise ArithmeticError("No timing scale")
    coeff = tune(s, a / scale, b / scale, count) if optimized else np.ones(count)
    grid = np.linspace(0.0, 1.0, 8001)
    space = basis(count)
    x = space(grid) @ coeff
    xp = space(grid, 1) @ coeff
    c, d = curve.loads(grid, mass, inertia)
    loads = c * x[:, None] + d * xp[:, None]

    def peak(u):
        return max(float((m @ facets.T).max()) for m in np.array_split(u, 40))

    uniform = np.sqrt(peak(c) / (1.0 - margin))
    limit = peak(loads)
    raw = cumulative_simpson(x**-0.5, x=grid, initial=0.0)
    lo = raw[-1] * np.sqrt(limit / (1.0 - margin))
    if seconds is not None:
        if not np.isfinite(seconds) or seconds <= 0.0:
            raise ValueError("Invalid duration")
        lo = seconds
    T = np.ceil(lo / PERIOD - 1.0e-10) * PERIOD
    stamps = raw * (T / raw[-1])
    coeff = coeff * (raw[-1] / T) ** 2
    return Pace(
        coeff,
        T,
        uniform,
        limit * (raw[-1] / T) ** 2,
        CubicSpline(stamps, grid),
        CubicSpline(grid, stamps),
    )


def setup(name, mount="arm", *, curve=None, pace_from_off=False, **kwargs):
    curve = Curve() if curve is None else curve
    rig, supply = make(mount)
    q, prep = stance(rig, name)
    I = Connection(rig.m).matrices(q[None])[0, :, :3]
    plan_supply = Supply(0.0, supply.total) if pace_from_off else supply
    facets, _ = hull(rig.geometry(q, extra=GUARD).allocator(plan_supply))
    pace = clock(curve, rig.mass, I, facets, **kwargs)
    return rig, supply, q, prep, curve, pace


def desired(curve, pace, t):
    s, v, a = pace.sample(t)
    p, ps, pss, R, ws, wss = curve.geometry(s)
    v = v[..., None]
    a = a[..., None]
    return p, ps * v, pss * v**2 + ps * a, R, ws * v, wss * v**2 + ws * a


class Following(Pilot):
    """Follow the spline through the existing sampled SO(3) controller."""

    def __init__(self, f, curve, pace):
        p, _, _, goal, _, _ = curve.geometry(1.0)
        super().__init__(f, p, goal, duration=pace.duration)
        if abs(self.end - pace.duration) > 1.0e-8:
            raise ArithmeticError("Clock rounding")
        ts = np.arange(2 * self.count + 1) * PERIOD * 0.5
        self.ref = desired(curve, pace, ts)

    def target(self, t, R):
        i = 2 * round(t / PERIOD)
        p, v, a, orient, w, alpha = self.ref
        error = R.inv() * orient[i]
        return p[i], v[i], a[i + 1], error, error.apply(w[i]), error.apply(alpha[i + 1])


def fly_curve(
    name="mixed",
    mount="arm",
    *,
    warm=True,
    curve=None,
    optimized=True,
    pace_from_off=False,
    seconds=None,
    resolution=1,
    strict=True,
    margin=0.2,
    count=18,
):
    rig, supply, q, prep, curve, pace = setup(
        name,
        mount,
        curve=curve,
        optimized=optimized,
        pace_from_off=pace_from_off,
        seconds=seconds,
        margin=margin,
        count=count,
    )
    if not warm and name not in READY_OPTIONS:
        raise ValueError("Prescribed poses require a warm start")
    prepare = prep is not None and not warm
    f = Flight(rig, supply, HOME if prepare else q, resolution=resolution)
    if prepare:
        f.phase("prepare", prep.timing()["seconds"], curve=prep.trajectory)
    wait = f.d.time
    servo = Following(f, curve, pace)
    f.phase(
        "guided", servo.count * PERIOD, law=servo, steps=servo.steps * servo.count, check_motion=True
    )
    offset, _, _, goal, _, _ = curve.geometry(1.0)
    f.finish(goal, offset, strict=strict, pointing=False)
    a = f.runs[-1].data
    t = a["t"]
    p, vel, _, orient, w, _ = desired(curve, pace, t)
    difference = np.linalg.norm(a["com"] - f.center - p, axis=1)
    theta = np.rad2deg((orient.inv() * rotation(a["qpos"][:, 3:7])).magnitude())
    times = pace.t_at_s(curve.nodes)
    # Record true COM arc length and pass-through speeds on the integration grid.
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(a["com"], axis=0), axis=1))]
    speed = np.linalg.norm(a["com_vel"], axis=1)
    gate_velocity = np.interp(times, t, speed)
    log = servo.hist
    for r in log:
        r["t"] += wait
    f.feedback = log
    levels = np.array([x["levels"] for x in log])
    f.stats.update(
        stance=name,
        mount=mount,
        kind="curve",
        warm=warm,
        prep_s=wait,
        tracking=True,
        fault=False,
        replan=False,
        fault_s=None,
        period_s=PERIOD,
        route_s=pace.duration,
        uniform_s=pace.uniform,
        curve_optimized=optimized,
        pace_from_off=pace_from_off,
        curve_peak=pace.peak,
        curve_length_m=arc[-1],
        gates=curve.gates.tolist(),
        gate_s=(times + wait).tolist(),
        gate_v=gate_velocity.tolist(),
        coeff=pace.coeff.tolist(),
        rotation_deg=float(np.rad2deg(goal.magnitude())),
        goal_zyx=angles(goal),
        error_mm=1000 * difference.max(),
        error_deg=theta.max(),
        clipped=sum(min(x["force_fraction"], x["moment_fraction"]) < 0.999999 for x in log),
        side_impulse_Ns=(levels[:, -2:].sum(0) * PERIOD * 1000).tolist(),
        seconds_requested=seconds,
        planned_margin=margin,
    )
    f.curve_reference = np.column_stack(
        [p, vel, orient.as_quat(scalar_first=True), w, difference, theta, arc]
    )
    if not np.isfinite(f.curve_reference).all():
        raise ArithmeticError("Non-finite curve reference or tracking errors")
    if strict and (f.stats["clipped"] or difference.max() > 0.0001 or theta.max() > 0.001):
        raise AssertionError(
            f"Path tracking exceeded: {difference.max()} m, {theta.max()} deg, {f.stats['clipped']} saturated ticks"
        )
    return f


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pose", choices=STANCES, default="mixed")
    parser.add_argument("--mount", choices=MOUNT, default="arm")
    parser.add_argument("--prepare", action="store_true", help="start at home and deploy first")
    parser.add_argument(
        "--gates", type=Path, help="CSV, no header: X,Y,Z in cm and unwrapped Z,Y,X angles in deg"
    )
    parser.add_argument("--uniform", action="store_true", help="use equal travel times per leg")
    parser.add_argument("--pace-from-off", action="store_true", help="use the shoulder-off schedule")
    parser.add_argument("--margin", type=float, default=0.2, help="reserved fraction, default 0.2")
    parser.add_argument("--out", type=Path, default=RESULTS / "custom" / "curve")
    parser.add_argument("--html", action="store_true")
    args = parser.parse_args()
    try:
        path = Curve() if args.gates is None else Curve(np.loadtxt(args.gates, delimiter=","))
        f = fly_curve(
            args.pose,
            args.mount,
            curve=path,
            warm=not args.prepare,
            optimized=not args.uniform,
            pace_from_off=args.pace_from_off,
            margin=args.margin,
        )
    except (OSError, ValueError, ArithmeticError, AssertionError) as exc:
        parser.error(str(exc))
    save(f, args.out, html=args.html)
    s = f.stats
    print(
        f"{s['curve_length_m']:.4f} m, {s['total_s']:.3f} s, {s['fuel_kg']:.4f} kg, {s['work_kJ']:.3f} kJ"
    )
    print(f"Peak tracking errors: {s['error_mm']:.6f} mm, {s['error_deg']:.7f} deg")
    print(f"Free drift: {s['hold_position_m']:.3g} m, {s['hold_error_deg']:.3g} deg")
    print(args.out)


if __name__ == "__main__":
    main()
