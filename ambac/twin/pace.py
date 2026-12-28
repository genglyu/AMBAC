"""Time-optimal path scaling with separating hyperplanes from jet allocation.

With phase s and x=(T0 ds/dt)^2, every force, moment and joint load is
C(s)*x+D(s)*x'. The minimum common saturation from the peak LP is convex
and positively homogeneous. Its dual gives a support line in (x,x').
"""

from dataclasses import dataclass

import numpy as np
from scipy.integrate import cumulative_simpson
from scipy.interpolate import BSpline, CubicSpline
from scipy.optimize import minimize

from .effort import REST, ZERO, State
from .path import Ref, demand

T0 = 35.0
RESERVE = 0.20


def basis(count, s):
    if count < 4:
        raise ValueError("Expected at least four B-spline coefficients")
    k = np.r_[np.zeros(3), np.linspace(0.0, 1.0, count - 2), np.ones(3)]
    b = BSpline(k, np.eye(count), 3)
    return b(s), b(s, 1)


@dataclass
class Affine:
    state: State
    dw: np.ndarray
    dtau: np.ndarray

    def at(self, x, dx):
        v = self.state
        return State(v.c, v.r, v.n, v.B, v.D, x * v.w + dx * self.dw, x * v.tau + dx * self.dtau)

    def support(self, rig, x, dx):
        u, f = rig.allocate(self.at(x, dx), peak=True)
        if f < 1.0e-10:
            return 0.0, 0.0, f
        y = np.array(rig.lp.h.getSolution().row_dual) * 0.001
        y1 = y[:6]
        n = rig.m.nu
        y2 = y[-n:] - y[-2 * n : -n]
        c = self.state.w @ y1 + self.state.tau @ y2
        d = self.dw @ y1 + self.dtau @ y2
        if abs(c * x + d * dx - f) > 1.0e-5 * max(1.0, f):
            raise AssertionError(f"Bad dual {c * x + d * dx} vs {f}")
        return c, d, f


def dynamics(rig, r):
    a = demand(rig, r)
    b = rig.at(r.q, REST, r.dq / (2 * T0), ZERO, r.w / (2 * T0), r.R.inv().apply(r.v) / (2 * T0))
    return Affine(a, b.w, b.tau)


class Grid:
    def __init__(self, rig, path, n=101, count=16, *, steering=None):
        self.rig = rig
        self.path = path
        self.s = np.linspace(0.0, 1.0, n)
        self.ref = r = path.sample(self.s * T0, T0)
        if (r.q - rig.range[0]).min() < 0 or (rig.range[1] - r.q).min() < 0:
            raise ValueError("Joint stops")
        self.speed = np.max(abs(r.dq) / rig.speed, axis=1) ** 2
        if steering is None:
            self.ops = [dynamics(rig, r[i]) for i in range(len(self.s))]
        else:
            # Freeze the link-local directions as a function of path phase.
            # This preserves the affine dependence on squared phase speed.
            clock, program = steering
            axes = program.directions(clock.stamp(self.s) * program.duration)
            saved = rig.steering, rig.steering_axes
            self.ops = []
            try:
                rig.steering = program
                for i, dirs in enumerate(axes):
                    rig.steering_axes = dirs
                    self.ops.append(dynamics(rig, r[i]))
            finally:
                rig.steering, rig.steering_axes = saved
        self.count = count
        self.B, self.V = basis(count, self.s)

    def supports(self, c):
        x = self.B @ c
        dx = self.V @ c
        coeff = np.array([o.support(self.rig, a, b) for o, a, b in zip(self.ops, x, dx, strict=True)])
        return coeff[:, :1] * self.B + coeff[:, 1:2] * self.V, coeff[:, 2]

    def assess(self, c, detail=False):
        x = self.B @ c
        dx = self.V @ c
        peak = self.speed * x
        for i, (a, b) in enumerate(zip(x, dx, strict=True)):
            _, f = self.rig.allocate(self.ops[i].at(a, b), peak=True)
            peak[i] = max(f, peak[i])
        return peak if detail else float(peak.max())

    def solve(self, *, reserve=RESERVE, maxiter=14):
        lim = 1.0 - reserve
        space = basis(self.count, np.linspace(0.0, 1.0, 501))[0]
        weights = np.full(len(space), 1 / (len(space) - 1))
        weights[[0, -1]] *= 0.5

        def cost(c):
            z = space @ c
            return weights @ z ** (-0.5), (-0.5 * weights @ ((z**-1.5)[:, None] * space))

        cuts = self.speed[:, None] * self.B
        c = np.ones(self.count)
        initial = None
        for step in range(maxiter):
            A, peak = self.supports(c)
            if step and peak.max() <= lim + 1.0e-5:
                break
            if step == 0:
                initial = max(peak.max(), self.speed.max())
                c *= lim / initial
                cuts = np.vstack([cuts, A])
            else:
                cuts = np.vstack([cuts, A[peak > lim + 1.0e-6]])
            result = minimize(
                cost,
                c,
                method="SLSQP",
                bounds=[(max(0.001, 0.025 / initial), 36.0 / initial)] * self.count,
                constraints={
                    "type": "ineq",
                    "fun": lambda u, cuts=cuts: lim - cuts @ u,
                    "jac": lambda u, cuts=cuts: -cuts,
                },
                jac=True,
                options=dict(ftol=5.0e-9, maxiter=150),
            )
            if not result.success:
                raise ArithmeticError(result.message)
            c = result.x
        else:
            raise ArithmeticError("Unresolved time-scaling constraints")
        return c, step + 1, T0 * np.sqrt(initial / lim)

    def metrics(self, c):
        """Exact minimum-throttle LP and positive motor work on this grid."""
        x = self.B @ c
        dx = self.V @ c
        samples = []
        for i, (a, b) in enumerate(zip(x, dx, strict=True)):
            op = self.ops[i].at(a, b)
            u, _ = self.rig.allocate(op)
            tau = op.tau - op.D @ u
            power = np.maximum(0.0, tau * self.ref.dq[i] * np.sqrt(a)).sum()
            samples.append([u.sum(), power])
        w = T0 / np.sqrt(x)
        I, W = np.trapezoid(np.array(samples) * w[:, None], x=self.s, axis=0)
        from .common import G0, ISP

        return float(np.trapezoid(w, x=self.s)), I / (ISP * G0), W * 0.001


class Timed:
    """Smooth phase clock, with a complete number of outer-loop periods."""

    def __init__(self, path, c):
        self.path = path
        self.key = path.key
        self.course = path.course
        self.c = np.asarray(c, float)
        if np.any(self.c <= 0) or not np.isfinite(self.c).all():
            raise ValueError("Invalid phase profile")
        s = np.linspace(0.0, 1.0, 8001)
        u = basis(len(c), s)[0] @ self.c
        stamps = cumulative_simpson(T0 / np.sqrt(u), x=s, initial=0.0)
        self.duration = float(stamps[-1])
        self.phase = CubicSpline(stamps / self.duration, s)
        self.stamp = CubicSpline(s, stamps / self.duration)
        self.gates = self.stamp(path.gates)

    def sample(self, t, T):
        x = np.clip(np.atleast_1d(t) / T, 0.0, 1.0)
        s = np.clip(self.phase(x), 0.0, 1.0)
        v = self.phase(x, 1)[:, None] / T
        dv = self.phase(x, 2)[:, None] / T**2
        r = self.path.sample(s, 1.0)
        return Ref(
            r.p,
            r.v * v,
            r.a * v**2 + r.v * dv,
            r.R,
            r.w * v,
            r.alpha * v**2 + r.w * dv,
            r.q,
            r.dq * v,
            r.ddq * v**2 + r.dq * dv,
        )

    def seconds(self, period=0.04):
        return float(np.ceil(self.duration / period - 1.0e-9) * period)


def optimize(rig, path, n=121, count=16, verify=481, reserve=RESERVE):
    g = Grid(rig, path, n=n, count=count)
    c, k, flat = g.solve(reserve=reserve)
    v = Grid(rig, path, n=verify, count=count)
    demand = v.assess(c)
    c *= min(1.0, (1.0 - reserve) / demand)
    return Timed(path, c), dict(rounds=k, peak_grid=demand, uniform=flat)


class Shared(Grid):
    """One clock that is feasible for several mechanisms or postures."""

    def __init__(self, grids):
        self.grids = grids
        self.count = grids[0].count
        self.B = grids[0].B
        if any(g.count != self.count or not np.array_equal(g.B, self.B) for g in grids):
            raise ValueError("Incompatible phase grids")
        self.speed = np.maximum.reduce([g.speed for g in grids])

    def supports(self, c):
        rows = [g.supports(c) for g in self.grids]
        return np.vstack([a for a, _ in rows]), np.hstack([b for _, b in rows])

    def assess(self, c, detail=False):
        a = np.array([g.assess(c, detail) for g in self.grids])
        return a if detail else float(a.max())


def together(pairs, n=121, count=16, verify=481, reserve=RESERVE):
    train = Shared([Grid(r, p, n=n, count=count) for r, p in pairs])
    c, rounds, uniform = train.solve(reserve=reserve)
    test = Shared([Grid(r, p, n=verify, count=count) for r, p in pairs])
    peak = test.assess(c)
    c *= min(1.0, (1.0 - reserve) / peak)
    return c, dict(rounds=rounds, uniform=uniform, peak_grid=peak)
