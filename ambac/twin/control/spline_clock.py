"""Variable-speed clocks for a smooth zero-momentum shape.

With s in [0,1] and x(s)=(ds/dt)^2, the required torque is affine in
x and dx/ds. Optimizing a finite set of clock coefficients never replaces
the full forward test at two integration steps.
"""

from dataclasses import dataclass, replace

import numpy as np
from scipy.interpolate import BSpline, CubicSpline
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from ...retiming import inertial_tangent
from ...spatial import Arc
from ..pace import T0, Timed, basis
from ..path import Ref
from ..slew import omega

MAX_KNOTS = 84


def clamped(controls):
    """Offsets from the initial angles. Triple endpoints impose rest through acceleration."""
    m, d = controls.shape
    knots = np.r_[np.zeros(5), np.linspace(0, 1, m + 1), np.ones(5)]
    return BSpline(knots, np.r_[np.zeros((3, d)), controls, controls[[-1, -1]]], 5)


def grid(modes, intervals):
    phase = np.linspace(0, 1, intervals + 1)
    b = clamped(np.eye(modes))
    return np.stack([b(phase, i) for i in range(3)])


class Curve:
    """Shape reference and diagnostic attitude. The controller can command only joints."""

    course = None
    gates = np.linspace(0, 1, 5)

    def __init__(self, inverse, target, controls):
        self.key = inverse.rig.key
        self.q0 = inverse.q0
        self.controls = np.asarray(controls, dtype=float)
        if (
            self.controls.ndim != 2
            or self.controls.shape[1] != len(self.q0)
            or not 1 <= len(self.controls) <= MAX_KNOTS
            or not np.isfinite(self.controls).all()
        ):
            raise ValueError("Invalid spline coefficients")
        self.spline = clamped(self.controls)
        n = 64 * len(self.controls)
        s = np.linspace(0, 1, 2 * n + 1)
        q, v, _ = self.shape(s)
        w = omega(inverse.conn, q, v)
        a, b, c = w[:-1:2], w[1::2], w[2::2]
        # Right multiplication because omega is expressed in the hull frame.
        rv = (a + 4 * b + c) / (6 * n) + np.cross(a, c) / (12 * n * n)
        attitudes = [np.eye(3)]
        for increment in Rotation.from_rotvec(rv).as_matrix():
            attitudes.append(attitudes[-1] @ increment)
        if (target.inv() * Rotation.from_matrix(attitudes[-1])).magnitude() > 1e-7:
            raise ArithmeticError("Inaccurate spline endpoint")
        qt = Rotation.from_matrix(attitudes).as_quat()
        sign = np.where((qt[:-1] * qt[1:]).sum(1) < 0, -1, 1)
        qt[1:] *= sign.cumprod()[:, None]
        self.orientation = CubicSpline(s[::2], qt)
        self.rate = CubicSpline(s[::2], w[::2])

    def shape(self, s):
        return self.q0 + self.spline(s), self.spline(s, 1), self.spline(s, 2)

    def sample(self, t, T):
        s = np.clip(np.atleast_1d(t) / T, 0.0, 1.0)
        p = np.zeros((len(s), 3))
        q, v, a = self.shape(s)
        return Ref(
            p,
            p.copy(),
            p.copy(),
            Rotation.from_quat(self.orientation(s)),
            self.rate(s) / T,
            self.rate(s, 1) / T**2,
            q,
            v / T,
            a / T**2,
        )


@dataclass
class Repeat:
    """Reuse a joint path. The diagnostic hull rotation is cumulative.

    Only the reference clock wraps at a cycle boundary. Flight integrates
    qpos, qvel, momentum and work continuously across every such boundary.
    """

    path: Timed
    relative: Rotation
    count: int

    def sample(self, t, T):
        if self.count < 2 or T <= 0:
            raise ValueError("Invalid cycle timing")
        length = T / self.count
        time = np.clip(np.atleast_1d(t), 0.0, T)
        cycle = np.minimum(np.floor(time / length + 1e-10).astype(int), self.count - 1)
        ref = self.path.sample(time - length * cycle, length)
        previous = Rotation.from_rotvec(cycle[:, None] * self.relative.as_rotvec())
        return replace(ref, R=previous * ref.R)


def requirements(inverse, motion, count, steps, limit):
    s = np.linspace(0, 1, steps + 1)
    clock, derivative = basis(count, s)
    q, v, a = motion.shape(s)
    arc = Arc(inverse.conn, motion.controls, steps, trajectory=(q, v, a))
    tau = arc.effort(np.zeros(3))[0]
    tangent = inertial_tangent(inverse.conn, q, v) * 0.5
    matrix = tau[:, :, None] * clock[:, None, :] + tangent[:, :, None] * derivative[:, None, :]
    rated = (matrix / inverse.rig.effort[None, :, None]).reshape(-1, count)
    speed = np.max(abs(v) / inverse.rig.speed, axis=1)
    return np.vstack((rated / limit, -rated / limit, speed[:, None] ** 2 * clock / limit**2)), matrix, v


@dataclass
class Schedule:
    path: Timed
    uniform: float
    estimated_work_kJ: float


def retime(inverse, motion, *, count=20, limit=0.95):
    """Minimize the discretized flight time. Add active rows, then check a 3x denser grid."""
    if not 4 <= count <= 128 or not 0 < limit <= 1:
        raise ValueError("Bad speed schedule")
    constraints, _, _ = requirements(inverse, motion, count, count * 10, limit)
    peak = float(np.max(constraints.sum(1)))
    if not np.isfinite(peak) or peak <= 1.0e-9:
        raise ArithmeticError("Degenerate path")
    scale = 1.0 / peak
    constraints *= scale
    rows = basis(count, np.linspace(0.0, 1.0, count * 18 + 1))[0]
    weights = np.ones(len(rows)) / (len(rows) - 1)
    weights[[0, -1]] *= 0.5

    def objective(z):
        x = rows @ z
        return 100 * weights @ (x**-0.5), (-50 * weights * x**-1.5) @ rows

    z = np.full(count, 0.9)
    active = constraints.sum(1) > 0.90
    for _ in range(24):
        A = constraints[active]
        opt = minimize(
            objective,
            z,
            method="SLSQP",
            jac=True,
            bounds=[(0.035, 28)] * count,
            constraints=dict(type="ineq", fun=lambda z, A=A: 1.0 - A @ z, jac=lambda z, A=A: -A),
            options=dict(maxiter=120, ftol=5.0e-8),
        )
        z = opt.x
        values = constraints @ z
        if max(values) < 1.00001:
            break
        active |= values > 1.00001
    if not np.isfinite(z).all() or min(z) <= 0:
        raise ArithmeticError("Invalid clock after numerical search")
    z *= scale
    check, matrix, tangent = requirements(inverse, motion, count, count * 30, limit)
    z /= max(1.0, max(check @ z))
    timed = Timed(motion, z * T0**2)
    work = np.maximum(0.0, (matrix @ z) * tangent).sum() / (len(tangent) - 1) * 0.001
    work *= (timed.duration / timed.seconds()) ** 2
    uniform = float(np.sqrt(np.max(check.sum(1))))
    return Schedule(timed, uniform, float(work))


def dilation(inverse, schedule, *, power=None, work=None):
    """Keep phase geometry. Scale positive work by T^-2 and peak power by T^-3.

    Use 0.5% numerical headroom on the requested energy/power ceilings and
    round upwards to a whole valve period. Measured bounds remain authoritative.
    """
    from ..flight import PERIOD

    motion = schedule.path
    T = motion.seconds()
    n = max(1200, 64 * len(motion.c))
    reference = motion.sample(np.linspace(0, T, n + 1), T)
    trajectory = (reference.q, reference.dq, reference.ddq)
    arc = Arc(inverse.conn, motion.path.controls, n, trajectory=trajectory)
    tau = arc.effort(np.zeros(3))[0]
    watts = np.maximum(0.0, tau * reference.dq).sum(1)
    kW = float(np.max(watts) / 1000)
    kJ = float(np.trapezoid(watts, dx=T / n) / 1000)
    times = [T]
    for bound, measured, degree in ((power, kW, 3), (work, kJ, 2)):
        if bound is None:
            continue
        if bound <= 0 or not np.isfinite(bound):
            raise ValueError("A nontrivial spline needs positive mechanical budgets")
        times.append(T * (measured / (0.995 * bound)) ** (1 / degree))
    t = float(np.ceil(max(times) / PERIOD - 1.0e-9) * PERIOD)
    return t, dict(
        uncapped_s=T,
        planned_peak_power_kW=kW * (T / t) ** 3,
        planned_work_kJ=kJ * (T / t) ** 2,
    )
