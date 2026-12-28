"""Finite-duration despin for an independently released rigid body.

All four positive inputs point in parallel. Instantaneous torque is
two-dimensional. The uncontrolled component of body angular momentum
can still change as the body frame turns, via h x (I^-1 h). Solve the
nonlinear endpoint in the actual inertia frame. No attitude or position
objective is imposed on the resulting direction of drift.
"""

from functools import lru_cache

import numpy as np
from scipy.optimize import minimize


def skew(v):
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def solve(unit, omega, stages=3, duration=1.2, cap=20000.0, interval=0.10):
    B = np.array(unit["wrench_local_per_N"])
    I = np.array(unit["inertia_local_kgm2"])
    H = I @ omega
    inv = np.linalg.inv(I)
    if stages < 2 or duration <= 0 or cap <= 0 or not 0 < interval <= duration:
        raise ValueError("Expected at least two positive-duration thrust intervals")
    if np.linalg.norm(H) < 1.0e-9:
        return np.zeros((stages, 4))
    n = 4 * stages
    T = B[3:] * cap
    dt = duration / round(duration / interval)
    # linearized body momentum system
    jac = np.zeros((stages, 3, n))
    for j in range(stages):
        jac[j, :, 4 * j : 4 * j + 4] = T
    # Keep the small axial residual numerically visible to SLSQP.
    W = np.eye(3) / 5000.0 + 0.08 * np.outer(B[:3, 0], B[:3, 0])

    @lru_cache(maxsize=2)
    def integrate(key):
        v = np.frombuffer(key, dtype=float).reshape(stages, 4)
        h = H.copy()
        J = np.zeros((3, n))
        for j in range(stages):
            tau = T @ v[j]

            def f(p, K, tau=tau, local=jac[j]):
                x = skew(p)
                w = inv @ p
                return tau + x @ w, local + (x @ inv - skew(w)) @ K

            for _ in range(round(duration / dt)):
                a, u = f(h, J)
                b, v1 = f(h + 0.5 * dt * a, J + 0.5 * dt * u)
                c, v2 = f(h + 0.5 * dt * b, J + 0.5 * dt * v1)
                d, v3 = f(h + dt * c, J + dt * v2)
                h += dt / 6 * (a + 2 * b + 2 * c + d)
                J += dt / 6 * (u + 2 * v1 + 2 * v2 + v3)
        return W @ h, W @ J

    # A tiny quadratic term breaks ties between equivalent valve mixes.
    def fun(v):
        return v.sum() + 0.0001 * (v @ v)

    result = None
    for s in [0, 1, -1]:
        y = np.zeros((stages, 4)) + 0.03
        y[0, 1] = 0.18
        if s:
            y[0, 1 + s] += 0.20
            y[1, 1 - s] += 0.2
        a = minimize(
            fun,
            y.ravel(),
            method="SLSQP",
            jac=lambda x: np.ones(n) + 0.0002 * x,
            constraints=[
                dict(
                    type="eq",
                    fun=lambda x: integrate(x.tobytes())[0],
                    jac=lambda x: integrate(x.tobytes())[1],
                )
            ],
            bounds=[(0.0, 1.0)] * n,
            options=dict(maxiter=120, ftol=2.0e-10),
        )
        if a.success and (not result or result.fun > a.fun):
            result = a
    if not result:
        raise ArithmeticError("no capture")
    values = result.x.reshape(stages, 4) * cap
    # Set numerical slack to exactly zero. Verify by independent MuJoCo replay.
    values[values < 1.0e-7] = 0.0
    return values
