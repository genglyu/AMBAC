"""Task-specific closed AMBAC shape optimization and phase retiming.

A constrained two-mode search lives on the same solid-body model as all other
experiments. After correcting the geometric phase, a second convex problem
trades positive work for time using the exact instantaneous reduced inertia.
"""

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from ..retiming import inertial_tangent
from ..spatial import Arc
from ..steering import differential, right_jacobian
from .clearance import audit
from .common import D2R
from .pace import T0, Timed, basis
from .path import ready
from .slew import Stroke, trajectory
from .turn import directions, effect


def functions(n, modes=2):
    return trajectory(np.zeros(modes), np.eye(modes), np.linspace(0.0, 1.0, n + 1))


def match(conn, goal, keys):
    """Refine the shape coefficients against a 400-interval rotation."""
    b = functions(32, len(keys))
    for _ in range(5):
        e = (goal.inv() * effect(conn, keys, 400)).as_rotvec()
        if np.linalg.norm(e) < 5.0e-11:
            return keys
        _, J = differential(conn, ready() + b[0] @ keys, b[1] @ keys, b)
        keys = keys - (np.linalg.pinv(J) @ e).reshape(keys.shape)
    raise ArithmeticError("Closed cycle correction")


def shape_search(inv, goal, regularization=1.5, spread=-6.0, *, release=False):
    rig, conn = inv.rig, inv.conn
    A, K = directions(conn, 1.0)
    vec = goal.as_rotvec()
    if np.linalg.norm(vec) < 0.001:
        raise ValueError("Use the small rotation controller")
    B = K @ (vec / np.linalg.norm(vec) * D2R * 6.0)
    low, high = rig.range
    lo = low + 0.109 * (high - low) - ready()
    hi = high - 0.109 * (high - low) - ready()
    # Conservative seed envelope, followed by an independent box test.
    lo[[1, 5]] = np.deg2rad(spread)
    lo[[2, 6]] = np.deg2rad(-3.0 if spread <= -5 else -7.0)
    hi[[9, 15]] = np.deg2rad(26.0)
    lo[[10, 16]] = np.deg2rad(-13.0)
    lo[[9, 15]] = np.deg2rad(-4.5)
    modes = 3 if release else 2
    initial = np.r_[A, B, np.clip(inv.K @ vec, lo, hi)] if release else np.r_[A, B]
    b = functions(24, modes)
    G = np.kron(b[0, 1:] if release else b[0, 1:-1], np.eye(20))
    lb, ub = (np.tile(v, len(G) // 20) for v in (lo, hi))
    U = np.kron(b[1], np.diag(1.0 / rig.speed))
    H = inv.H
    V = np.kron(b[2], np.diag(1.0 / rig.effort) @ H)
    Q = np.kron((b[1].T @ b[1]) / 24, H / 2.0e6)

    def fun(z):
        # Smooth peak approximations at the departure inertia seed the
        # nonlinear shape search. True torques enter the clock and rollout.
        a = U @ z
        d = V @ z
        peak = (a**12).mean() ** (1 / 12)
        load = (d**8).mean() ** (1 / 16)
        value = 1.25 * peak + 1.12 * load + regularization * (z @ Q @ z) + 0.14 * z @ z
        grad = (
            1.25 * U.T @ ((a / peak) ** 11) / len(a)
            + 0.56 * V.T @ ((d / load**2) ** 7) / (load * len(d))
            + 2 * regularization * Q @ z
            + 0.28 * z
        )
        return value, grad

    last = None
    C = functions(18, modes)

    def eq(z):
        nonlocal last
        if last is None or not np.array_equal(last[0], z):
            keys = z.reshape(modes, -1)
            p, J = differential(conn, ready() + C[0] @ keys, C[1] @ keys, C)
            e = (goal.inv() * p).as_rotvec()
            last = z.copy(), e, np.linalg.solve(right_jacobian(e), J)
        return last[1:]

    result = minimize(
        fun,
        initial,
        jac=True,
        method="SLSQP",
        constraints=[
            dict(type="eq", fun=lambda x: eq(x)[0], jac=lambda x: eq(x)[1]),
            dict(
                type="ineq",
                fun=lambda x: np.r_[G @ x - lb, ub - G @ x],
                jac=lambda x: np.vstack([G, -G]),
            ),
        ],
        options=dict(maxiter=72, ftol=1.0e-6),
    )
    if np.linalg.norm(eq(result.x)[0]) > 0.001:
        raise ValueError("No feasible stroke on this branch")
    keys = match(conn, goal, result.x.reshape(modes, -1))
    q = trajectory(ready(), keys, np.linspace(0.0, 1.0, 481))[0]
    if (
        np.min(np.minimum(q - low, high - q) / (high - low)) < 0.10
        or not audit(rig.key, q, False)["passed"]
    ):
        raise ValueError("Inadequate clearance or range")
    return keys


def loads(inv, keys, n, count):
    s = np.linspace(0, 1, n + 1)
    a, b = basis(count, s)
    shape = trajectory(inv.q0, keys, s)
    p, vel, _ = shape
    arc = Arc(inv.conn, keys, n, trajectory=shape)
    tau = arc.effort(np.zeros(3))[0]
    tangent = inertial_tangent(inv.conn, p, vel)
    # x=(ds/dt)^2. Normalized joint effort is linear in (x, x').
    effort = tau[:, :, None] * a[:, None, :] + 0.5 * tangent[:, :, None] * b[:, None, :]
    terms = effort / inv.rig.effort[None, :, None]
    speed = (abs(vel) / inv.rig.speed).max(1) ** 2
    weights = np.full(n + 1, 1.0 / n)
    weights[[0, -1]] *= 0.5
    work = (effort * vel[:, :, None] * (weights * 0.001)[:, None, None]).reshape(-1, count)
    return terms.reshape(-1, count), speed[:, None] * a, work


def retime(inv, stroke, penalty=0.0, count=18, headroom=0.15):
    """Minimize T + penalty * W[kJ]. Use active constraints only."""
    lim = 1.0 - headroom
    t, v, w = loads(inv, stroke.keys, 144, count)
    M = np.vstack([t / lim, -t / lim, v / lim**2])
    base = 1.0 / stroke.T**2
    S = basis(count, np.linspace(0, 1, 501))[0]
    weights = np.full(501, 0.002)
    weights[[0, -1]] *= 0.5

    def obj(c):
        x = S @ c
        z = w @ c
        grad = ((-0.5 * weights * x**-1.5) @ S) + penalty * np.sum(w[z > 0], axis=0)
        return weights @ x ** (-0.5) + penalty * np.maximum(0, z).sum(), grad

    c = np.full(count, base)
    active = np.max(M, axis=1) * base > 0.5
    for _ in range(20):
        B = M[active]
        r = minimize(
            obj,
            c,
            method="SLSQP",
            jac=True,
            bounds=[(base * 0.02, base * 10)] * count,
            constraints=dict(type="ineq", fun=lambda x, B=B: 1.0 - B @ x, jac=lambda x, B=B: -B),
            options=dict(maxiter=160, ftol=1.0e-8),
        )
        c = r.x
        y = M @ c
        if y.max() <= 1.000001:
            break
        active |= y > 1.0
    else:
        raise ArithmeticError("Clock infeasible")
    t, v, w = loads(inv, stroke.keys, 480, count)
    c /= max(1.0, abs(t @ c).max() / lim, (v @ c).max() / lim**2)
    timed = Timed(stroke, T0**2 * c)
    T = timed.seconds()
    return timed, T, float(np.maximum(0.0, w @ c).sum() * (timed.duration / T) ** 2)


def optimized(inv, vec, *, count=6, penalty=0.0, regularization=1.5, spread=-6.0):
    step = Rotation.from_rotvec(vec / count)
    keys = shape_search(inv, step, regularization, spread)
    stroke = Stroke(inv.rig, inv.conn, keys, step)
    timed, T, W = retime(inv, stroke, penalty=penalty)
    stroke.clock = timed.phase
    stroke.optimization = dict(
        uniform_s=stroke.T,
        clock=timed.c.tolist(),
        keys=keys.tolist(),
        work_kJ=W,
        penalty=penalty,
        regularization=regularization,
        spread=spread,
    )
    stroke.T = T
    return stroke, count
