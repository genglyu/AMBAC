"""Dense integration and first-order shooting corrections before the independent MuJoCo run."""

from dataclasses import replace

import casadi as ca
import numpy as np
from scipy.linalg import null_space
from scipy.optimize import linprog

from .transcribe import curve


def model(rhs, n, m):
    x = ca.SX.sym("x", 13)
    q, v, a = [ca.SX.sym(k, n) for k in ("q", "v", "a")]
    u = ca.SX.sym("u", m)
    args = [x, q, v, a, u]
    fx = rhs(*args)[0]
    lin = ca.Function("linear", args, [ca.jacobian(fx, ca.vertcat(*args))])
    b = ca.SX.sym("b", n)
    dt = ca.SX.sym("dt")
    d = ca.SX.sym("h")
    s = ca.SX.sym("s")

    def rate(z, t):
        y = curve(q, v, a, b, dt, t)
        return rhs(z, *y, u)[0]

    k1 = rate(x, s)
    k2 = rate(x + d / 2 * k1, s + d / (2 * dt))
    k3 = rate(x + d / 2 * k2, s + d / (2 * dt))
    k4 = rate(x + d * k3, s + d / dt)
    nxt = x + (k1 + 2 * k2 + 2 * k3 + k4) * d / 6
    return ca.Function("rk4", args + [b, dt, s, d], [nxt]), lin


def factors(dt):
    N = len(dt)
    a = np.eye(N + 1)
    v = np.zeros_like(a)
    q = np.zeros_like(a)
    for j, h in enumerate(dt):
        q[j + 1], v[j + 1], _ = curve(q[j], v[j], a[j], a[j + 1], h, 1)
    return q, v, a


def simulate(plan, func, *, diff=True):
    step, jac = func
    n, N = plan.accel.shape
    m = plan.force.shape[0]
    x = np.r_[1.0, np.zeros(12)]
    points = [x]
    C, V, A = factors(plan.dt)
    tol = np.zeros((13, n * N + m * (N - 1)))
    for j, h in enumerate(plan.dt):
        y = plan.joints[:, j], plan.rates[:, j], plan.accel[:, j], plan.accel[:, j + 1]
        u = plan.force[:, j]
        count = max(20, int(np.ceil(h / 0.019)))
        inc = h / count
        F = np.eye(13)
        d = np.zeros((13, 4 * n + m))
        for i in range(count):
            z = np.asarray(step(x, *y[:3], u, y[3], h, i / count, inc)).ravel()
            if diff:
                s = (i + 0.5) / count
                mid = curve(*y, h, s)
                # A midpoint linearization around the dense, fourth order rollout.
                J = np.array(jac((x + z) / 2, *mid, u))
                M = np.linalg.solve(np.eye(13) - inc * 0.5 * J[:, :13], J * inc)
                R = np.eye(13) + M[:, :13]
                p, v, a = np.split(M[:, 13 : 13 + 3 * n], 3, axis=1)
                d = R @ d + np.column_stack(
                    (
                        p,
                        v + p * h * s,
                        a * (1 - s) + v * h * (s - 0.5 * s**2) + p * h * h * (0.5 * s**2 - s**3 / 6),
                        a * s + v * h * 0.5 * s**2 + p * h * h * s**3 / 6,
                        M[:, 13 + 3 * n :],
                    )
                )
                F = R @ F
            x = z
        points.append(x)
        if diff:
            tol = F @ tol
            tol[:, n * N + j * m : n * N + (j + 1) * m] += d[:, 4 * n :]
            ctrl = [C[j], V[j], A[j], A[j + 1]]
            tol[:, : n * N] += sum(
                np.kron(b[None, :], p)
                for b, p in zip(ctrl, np.split(d[:, : 4 * n], 4, axis=1), strict=True)
            )
    return np.asarray(points).T, tol


def force_delta(plan, J, e, rig, ids, static):
    m, N = plan.force.shape
    cap = rig.caps[ids]
    # Treat zero valves as unavailable for this correction.
    ratio = (plan.force.T / cap).ravel()
    choice = np.flatnonzero(ratio > 2.0e-7)
    if not len(choice):
        return
    k = len(choice)
    eq = J[: len(e), -m * N :][:, choice] * cap[choice % m]
    b = -e
    if static:
        B = rig.at(plan.joints[:, 0]).B[:3, ids] * cap / rig.bank
        eq = np.vstack((eq, np.kron(np.eye(N), B)[:, choice]))
        b = np.r_[b, -(B @ (plan.force / cap[:, None])).T.ravel()]
    bank = np.kron(np.eye(N), rig.aux[ids].astype(float) * cap / rig.bank)[:, choice]
    ub = 0.985 - (rig.aux[ids][None, :] @ plan.force).ravel() / rig.bank
    A = np.r_[bank, np.eye(k), -np.eye(k)]
    r = linprog(
        np.r_[np.zeros(k), 1.0],
        A_ub=np.c_[A, np.r_[np.zeros(N), -np.ones(2 * k)]],
        b_ub=np.r_[ub, np.zeros(2 * k)],
        A_eq=np.c_[eq, np.zeros(len(eq))],
        b_eq=b,
        bounds=list(zip(-ratio[choice], 0.985 - ratio[choice], strict=True)) + [(0, 0.2)],
        options={"primal_feasibility_tolerance": 1e-10, "dual_feasibility_tolerance": 1e-10},
    )
    if not r.success:
        return
    ratio[choice] += r.x[:-1]
    return replace(plan, force=np.maximum(0, ratio.reshape(N, m).T * cap[:, None]))


def close(plan, goal, rig, ids, rhs, *, static=False):
    n, N = plan.accel.shape
    t = np.rint(plan.dt / 0.04) * 0.04
    C, V, A = factors(t)
    if np.any(t <= 0) or not np.allclose(plan.dt, t, rtol=0, atol=1e-6):
        raise ValueError("Undivided clock")
    a = plan.accel.copy()
    a[:, [0, -1]] = 0.0
    trim = null_space(V[-1:, 1:-1])
    a[:, 1:-1] = a[:, 1:-1] @ trim @ trim.T

    def rep(plan, a):
        return replace(plan, dt=t, accel=a, rates=a @ V.T, joints=plan.joints[:, 0:1] + a @ C.T)

    plan = rep(plan, a)
    force = np.where(plan.force >= rig.caps[ids, None] * 1e-8, plan.force, 0.0)
    plan = replace(plan, force=force)
    target = np.r_[goal.as_quat(scalar_first=True), np.zeros(9)]
    func = model(rhs, n, len(ids))
    length = 3 if not len(ids) else 6 if static else 12
    history = []
    for _ in range(6):
        poses, J = simulate(plan, func)
        e = (poses[:, -1] - target)[1 : 1 + length]
        history.append(float(max(abs(e))))
        if max(abs(e)) < 1e-9:
            break
        if len(ids):
            upd = force_delta(plan, J[1:], e, rig, ids, static)
            if upd is None:
                break
            plan = upd
        else:
            M = np.kron(trim, np.eye(n))
            delta = -M @ np.linalg.lstsq(J[1:4, n:-n] @ M, e, rcond=None)[0]
            a[:, 1:-1] += delta.reshape(-1, n).T
            plan = rep(plan, a)
    return plan, history
