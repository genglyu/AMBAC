"""Restore cyclic endpoint conditions and re-shoot in the original acceleration model."""

from dataclasses import replace

import numpy as np
from scipy.linalg import null_space
from scipy.optimize import linprog

from ...flight import PERIOD
from ..coupled.command import Program
from ..coupled.correct import factors, model, simulate
from ..coupled.dynamics import body, fdyn
from ..coupled.guards import samples
from .plant import TICKS


def kernel(window, *, cyclic):
    Q, V, _ = factors(TICKS * PERIOD)
    # End accelerations vanish too, including when stepping into a rigid window.
    rows = np.stack((Q[-1], V[-1])) if cyclic else V[-1:]
    return np.pad(null_space(rows[:, 1 + window : -1 - window]), ((1 + window, 1 + window), (0, 0)))


def project(a, plan, locked):
    """Project only on the permitted subspaces, never add a locked degree of freedom."""
    P = kernel(a.window, cyclic=True)
    W = kernel(0, cyclic=False)
    acc = np.zeros_like(plan.accel)
    if not locked:
        acc[: a.n] = plan.accel[: a.n] @ P @ P.T
    if a.fraction:
        acc[-3:] = plan.accel[-3:] @ W @ W.T
    force = np.where(plan.force * plan.dt > 0.002, plan.force, 0)
    if not locked and a.window:
        force[:, a.window : -a.window] = 0
    if force.sum(0) @ plan.dt < 0.005:
        force.fill(0)
    return rebuild(a, replace(plan, force=force), acc)


def rebuild(a, plan, acc):
    Q, V, _ = factors(plan.dt)
    return replace(plan, accel=acc, rates=acc @ V.T, joints=a.start[:, None] + acc @ Q.T)


def strip(plan):
    return replace(plan, accel=plan.accel[:-3], rates=plan.rates[:-3], joints=plan.joints[:-3])


def correct(a, plan, J, e, locked, limits):
    """Find a near-neighbouring feasible impulse, including currently idle valves."""
    r, ids = a.rig, a.ids
    m, N = plan.force.shape
    cap = r.caps[ids]
    x = (plan.force.T / cap).ravel()
    B = r.at(a.start).B[:3, ids] * cap / r.bank
    terminal = J[1:7, -m * N :] * np.tile(cap, N)
    eq = np.vstack((terminal, np.kron(np.eye(N), B)))
    b = np.r_[-e, -eq[6:] @ x]
    bank = np.kron(np.eye(N), r.aux[ids] * cap / r.bank)
    ceiling = np.full((N, m), 0.984)
    if limits is not None:
        ceiling[limits.T == 0] = 0
    if not locked and a.window:
        ceiling[a.window : -a.window] = 0
    # First use the active support alone, then allow a reserve of small pulses.
    for support in (x > 0, ceiling.ravel() > 0):
        k = np.flatnonzero(support)
        scale = np.tile(cap, N)[k] * np.repeat(plan.dt, m)[k] / r.bank
        for threshold in (1e-5, 0.002, 0.05):
            width = threshold
            result = linprog(
                scale,
                bank[:, k],
                0.985 - bank @ x,
                eq[:, k],
                b,
                bounds=list(
                    zip(
                        np.maximum(-x[k], -width),
                        np.minimum(width, ceiling.ravel()[k] - x[k]),
                        strict=True,
                    )
                ),
                options={"primal_feasibility_tolerance": 1e-10, "dual_feasibility_tolerance": 1e-10},
            )
            if result.success:
                x[k] += result.x
                return replace(plan, force=np.maximum(0, x.reshape(N, m).T * cap[:, None]))
    return None


def shoot(a, plan, locked, limits=None):
    n, m = a.rig.m.nu, len(a.ids)
    rhs = fdyn(body(a.rig, a.ids), n, m)
    func = model(rhs, n, m)
    h = project(a, plan, locked)
    target = np.r_[a.request.target.as_quat(scalar_first=True), np.zeros(9)]
    errors = []
    bases = []
    if not locked:
        bases.append(np.kron(kernel(a.window, cyclic=True), np.eye(n)[:, :-3] * a.rig.speed[:-3]))
    if a.fraction:
        bases.append(np.kron(kernel(0, cyclic=False), np.eye(n)[:, -3:] * a.rig.speed[-3:]))
    for _ in range(6):
        poses, J = simulate(h, func)
        e = (poses[:, -1] - target)[1:7]
        errors.append(float(max(abs(e))))
        if max(abs(e)) < 2e-9 and (
            not h.force.any() or abs(a.rig.at(a.start).B[:3, a.ids] @ h.force).max() < 1e-7
        ):
            break
        if h.force.any():
            update = correct(a, h, J, e, locked, limits)
            if update is not None:
                h = update
                continue
        if not bases:
            break
        # With all valves off, total H is invariant; three coordinates suffice.
        k = 6 if h.force.any() else 3
        M = np.column_stack(bases)
        delta = -M @ np.linalg.lstsq(J[1 : k + 1, : M.shape[0]] @ M, e[:k], rcond=1e-9)[0]
        h = rebuild(a, h, h.accel + delta.reshape(-1, n).T)
    if errors[-1] > 1.0e-7:
        raise ArithmeticError(f"Shooting residual {errors[-1]:.6g}")
    program = Program.from_proposal(h, a.rig, a.ids)
    validate(a, program, locked)
    return h, program, errors


def validate(a, program, locked):
    r = a.rig
    program.validate(r, "both")
    if not np.array_equal(program.ticks, TICKS):
        raise ValueError("Unmatched actuator clock")
    z = program.ddq
    Q, _, _ = factors(program.ticks * PERIOD)
    w = a.window
    if np.max(abs(z[: a.n] @ Q[-1])) > 1e-8:
        raise ValueError("Unreturned limb posture")
    if locked and z[:-3].any() or not a.fraction and z[-3:].any():
        raise ValueError("A locked motor has a motion reference")
    if (
        not locked
        and w
        and (program.levels[:, w:-w].any() or z[:-3, : w + 1].any() or z[:-3, -w - 1 :].any())
    ):
        raise ValueError("Moving port fired or a window was violated")
    if abs(r.at(a.start).B[:3] @ program.levels).max() > 5e-5:
        raise ValueError("Net force in a pure couple")


def preflight(a, plan, locked):
    """Quick checks before spending the independent high-resolution replay."""
    r = a.rig
    q = samples(plan, 24)
    if not (q > r.range[0]).all() or not (q < r.range[1]).all():
        raise ArithmeticError("Position limit")
    # Preview the wheel margin at the sub-block extrema of the quadratic speed.
    dt = plan.dt
    acc = plan.accel
    slope = np.diff(acc, axis=1)
    f = np.clip(-acc[:, :-1] / np.where(slope == 0, 1, slope), 0, 1)
    rate = plan.rates[:, :-1] + dt * f * (acc[:, :-1] + f * slope / 2)
    if np.max(abs(rate) / r.speed[:, None]) > 0.988:
        raise ArithmeticError("Rate limit between nodes")
