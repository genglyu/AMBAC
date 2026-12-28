"""Path-speed optimization at zero angular momentum on a floating base.

For the same shape curve, steering is invariant to monotone re-timing. Use
x(s) = (ds/dt)^2 > 0 so the actuator torques are affine in x and dx/ds,
including the reaction of the unpowered base. The peak mechanical power
constraint is optional. All proposals still require integration in time.
"""

from dataclasses import dataclass
from functools import lru_cache

import mujoco as mj
import numpy as np
from scipy.integrate import cumulative_simpson
from scipy.interpolate import BSpline
from scipy.optimize import minimize

from .continuation import shape_spline
from .spatial import ZERO, Arc
from .steering import retime, shape


@lru_cache(maxsize=10)
def spline(count):
    if not 4 <= count <= 72:
        raise ValueError("Use between four and 72 coefficients")
    return BSpline(np.r_[np.zeros(3), np.linspace(0.0, 1.0, count - 2), np.ones(3)], np.eye(count), 3)


def lift(q0, k, s):
    q0 = np.array(q0)
    delta = np.asarray(k) - q0
    # B(0)=0, B(1) selects the endpoint. Derivatives vanish at both ends.
    f = shape_spline(len(k))
    q, v, a = [f(s, nu=j) @ delta for j in range(3)]
    return q0 + q, v, a


def inertial_tangent(conn, q, v):
    """Joint inertia times the path tangent, after eliminating the base."""
    m, d = conn.m, conn.d
    M = np.empty((m.nv, m.nv))
    tangent = np.empty_like(v)
    for j in range(len(v)):
        d.qpos[7:] = q[j]
        mj.mj_fwdKinematics(m, d)
        mj.mj_crb(m, d)
        mj.mj_fullM(m, d, M)
        p = M[:, 6:] @ v[j]
        tangent[j] = p[6:] - M[6:, :6] @ np.linalg.solve(M[:6, :6], p[:6])
    return tangent


@dataclass
class Clock:
    coefficients: list
    seconds: float

    @classmethod
    def from_coefficients(cls, coefs):
        if not np.isfinite(coefs).all() or np.min(coefs) <= 0.0:
            raise ValueError("Time must run forwards")
        a = cls(np.asarray(coefs).tolist(), 0.0)
        a.seconds = float(a.map()[1][-1])
        return a

    @classmethod
    def constant(cls, t):
        if t <= 0 or not np.isfinite(t):
            raise ValueError("Invalid duration")
        return cls([1.0 / t**2] * 4, float(t))

    def map(self):
        s = np.linspace(0.0, 1.0, 16385)
        values = spline(len(self.coefficients))(s) @ self.coefficients
        return s, cumulative_simpson(1.0 / np.sqrt(values), x=s, initial=0.0)

    def samples(self, path, n):
        s, t = self.map()
        if abs(t[-1] - self.seconds) > 1.0e-8:
            raise ValueError("Clock duration does not match coefficients")
        # Use the inverse of the positive integral. Cubic Hermite slopes
        # ds/dt are known at every point of this mesh.
        from scipy.interpolate import CubicHermiteSpline

        f = spline(len(self.coefficients))
        values = f(s) @ self.coefficients
        phase = CubicHermiteSpline(t, s, np.sqrt(values))(np.linspace(0, t[-1], n + 1))
        phase[[0, -1]] = [0.0, 1.0]
        if np.min(np.diff(phase)) <= 0.0:
            raise ArithmeticError("Nonmonotonic trajectory timing")
        q, v, a = lift(path.q0, path.keys, phase)
        x = f(phase) @ self.coefficients
        dx = f(phase, nu=1) @ self.coefficients
        return np.stack((q, v * np.sqrt(x[:, None]), a * x[:, None] + v * (0.5 * dx[:, None])))


class Profile:
    """Sample a curve once, then vary time without reseeding the controls."""

    def __init__(self, conn, path, resolution=1040):
        self.path = path
        self.s = np.linspace(0, 1, resolution + 1)
        a = Arc(conn, path.keys, resolution, trajectory=shape(path.q0, path.keys, resolution))
        self.v = a.v
        self.tau = a.effort(ZERO)[0]
        self.tangent = inertial_tangent(conn, a.q, a.v)
        self.metrics = dict(
            torque=abs(self.tau).max(),
            rate=abs(self.v).max(),
            peak_power=np.maximum(self.tau * self.v, 0.0).sum(axis=1).max(),
            work=np.trapezoid(np.maximum(self.tau * self.v, 0.0).sum(axis=1), self.s),
            fuel=0.0,
        )

    def predict(self, clock):
        co = clock.coefficients
        f = spline(len(co))
        p = f(self.s) @ co
        v = self.v * np.sqrt(p[:, None])
        tau = self.tau * p[:, None] + 0.5 * self.tangent * (f(self.s, nu=1) @ co)[:, None]
        W = np.maximum(self.v * tau, 0.0).sum(axis=1)
        return dict(
            time=clock.seconds,
            work=np.trapezoid(W, self.s),
            peak_power=(W * np.sqrt(p)).max(),
            torque=abs(tau).max(),
            rate=abs(v).max(),
        )

    def design(self, opt, count=21, samples=160):
        base = retime(opt, self.metrics)
        flat = Clock.constant(base)
        if count == 0:
            return flat
        f = spline(count)
        ix = np.unique(np.rint(np.linspace(0, len(self.s) - 1, samples + 1)).astype(int))
        s = self.s[ix]
        w = np.gradient(s)
        w[[0, -1]] *= 0.5
        # Unit decision vector is the original uniform timing.
        B = f(s)
        dB = f(s, nu=1)
        A = (
            self.tau[ix, :, None] * B[:, None, :] + 0.5 * self.tangent[ix, :, None] * dB[:, None, :]
        ) / base**2
        speed = self.v[ix]
        effort = A * speed[:, :, None]
        T = A.reshape(-1, count) / opt.cap
        V = B * (np.max(np.abs(speed), axis=1, keepdims=True) / (base * np.deg2rad(opt.rate))) ** 2
        constraints = np.vstack([T, -T, V])
        cf = opt.weights.time * base / 10.0
        ce = opt.weights.work / 250_000.0

        def cost(x):
            v = 1.0 / np.sqrt(B @ x)
            value = cf * w @ v
            grad = (-0.5 * cf * w * v**3) @ B
            if ce:
                positive = (effort @ x) > 0
                j = (positive[:, None, :] @ effort)[:, 0, :]
                g = ce * w @ j
                value += g @ x
                grad += g
            return value, grad

        def power(x):
            v = np.sqrt(B @ x) / base
            return 1.0 - v * np.maximum(effort @ x, 0.0).sum(1) / opt.power_limit

        def power_gradient(x):
            v = np.sqrt(B @ x)
            j = (((effort @ x) > 0)[:, None, :] @ effort)[:, 0, :]
            return -(v[:, None] * j + (0.5 * (j @ x) / v)[:, None] * B) / (base * opt.power_limit)

        # Cutting planes reduce each SQP iteration to just the rows close
        # to the current torque/speed envelope, checking all rows on return.
        x = np.ones(count)
        active = (constraints @ x) > 0.64
        for _ in range(12):
            C = constraints[active]
            limits = [dict(type="ineq", fun=lambda a, C=C: 1.0 - C @ a, jac=lambda a, C=C: -C)]
            if opt.power_limit:
                limits.append(dict(type="ineq", fun=power, jac=power_gradient))
            result = minimize(
                cost,
                x,
                jac=True,
                method="SLSQP",
                bounds=[(0.018, 32.0)] * count,
                constraints=limits,
                options=dict(maxiter=110, ftol=5.0e-10),
            )
            x = result.x
            if not np.all(np.isfinite(x)) or (x <= 0.0).any():
                return flat
            missing = (~active) & (constraints @ x > 0.999)
            if not missing.any():
                break
            active |= missing
        clock = Clock.from_coefficients(x / base**2)
        m = self.predict(clock)
        # Recheck between optimization nodes. A single speed scale preserves
        # the geometric phase and keeps all pointwise maxima inside bounds.
        scale = 1.012 * max(
            np.sqrt(m["torque"] / opt.cap),
            m["rate"] / np.deg2rad(opt.rate),
            np.cbrt(m["peak_power"] / opt.power_limit) if opt.power_limit else 0.0,
        )
        # The optimum may have unused capacity when positive work matters.
        k = retime(opt, {**m, "fuel": 0.0})
        clock = Clock.from_coefficients(x / (base * max(scale, k)) ** 2)
        pred = self.predict(clock)
        uniform = self.predict(flat)
        if opt.weights.loss(0, pred["work"], pred["time"]) < opt.weights.loss(
            0, uniform["work"], uniform["time"]
        ):
            return clock
        return flat
