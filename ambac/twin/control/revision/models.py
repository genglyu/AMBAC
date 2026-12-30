"""Keep actuator ratings fixed while changing a hull's unknown mass and inertia."""

from copy import copy
from dataclasses import replace
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from ...flight import PERIOD
from ..coupled.command import Program
from ..coupled.transcribe import Proposal
from ..economy.plant import RATED, momentum
from ..economy.shoot import preflight, shoot, validate


def changed(base, delta_kg):
    """Remove mass with the same distribution as the *original* unsplit hull.

    All three rotors are retained, with unchanged inertia, speed and torque.
    The exterior, the hinges, all firing points and the joint motor limits stay fixed.
    """
    m0 = float(base.original.m.body_mass[1])
    if base.fraction != RATED or not -0.25 * m0 <= delta_kg <= 0:
        raise ValueError("Outside the registered hull model")
    delta_K = base.original.m.body_inertia[1] * (delta_kg / m0)

    def variant(source):
        r = copy(source)
        m = r.m = copy(source.m)
        m.body_mass[1] += delta_kg
        m.body_inertia[1] += delta_K
        K = m.body_inertia[1]
        if min(K) <= 0 or max(K) * 2 > sum(K):
            raise ValueError("Invalid remaining hull inertia")
        r.d = mj.MjData(m)
        r.M = np.zeros((m.nv, m.nv))
        mj.mj_setConst(m, r.d)
        r.mass = float(sum(m.body_mass))
        if abs(r.mass - source.mass - delta_kg) > 1e-7:
            raise ArithmeticError("Incorrect mass change")
        return r

    r = variant(base.rig)
    r.table = base.original.table + [
        SimpleNamespace(name=r.m.joint(i).name) for i in range(r.m.njnt - 3, r.m.njnt)
    ]
    orig = variant(base.original)
    c, A = momentum(r.m, base.start)
    c0, B = momentum(orig.m, base.start[:-3])
    if (
        np.max(abs(c - c0)) > 1e-9
        or np.max(abs(A[:, :-3] - B)) > 1e-7
        or np.max(abs(A[:, -3:] - base.inertia * np.eye(3))) > 1e-7
        or len(r.table) != r.m.nu
    ):
        raise ArithmeticError("Different rotor fixture or motor order")
    x = base.check.x
    pos = x.pos.copy()
    pos[:3] = -c
    state = replace(x, pos=pos, com=np.zeros(3))
    return replace(base, rig=r, original=orig, check=replace(base.check, x=state))


def proposal(a, p):
    return Proposal(None, None, p.ddq, None, p.levels[a.ids], p.ticks * PERIOD)


def revise(a, command, locked):
    """Shoot the recalled clock and shape on the estimate with the registered valves."""
    validate(a, command, locked)
    seed = proposal(a, command)
    # Keep 14 percent of the original rotor acceleration amplitudes in reserve
    # when re-solving. Re-check the true torque peak through the complete RK4 run.
    accel = seed.accel.copy()
    accel[-3:] *= 0.86
    seed = replace(seed, accel=accel)
    if not locked and not seed.force.any():
        motion, trial, errors = rephase(a, seed)
    else:
        motion, trial, errors = shoot(a, seed, locked)
    preflight(a, motion, locked)
    if not isinstance(trial, Program):
        raise ArithmeticError("Malformed trajectory")
    return trial, errors


def rephase(a, seed):
    """Preserve a zero-thrust limb cycle; change only wheel accelerations."""
    from ..coupled.correct import model, simulate
    from ..coupled.dynamics import body, fdyn
    from ..economy.shoot import kernel, rebuild

    r = a.rig
    n, m = r.m.nu, len(a.ids)
    f = model(fdyn(body(r, a.ids), n, m), n, m)
    W = np.kron(kernel(0, cyclic=False), np.eye(n)[:, -3:] * r.speed[-3:])
    target = a.request.target.as_quat(scalar_first=True)
    h = rebuild(a, seed, seed.accel)
    errors = []
    for _ in range(7):
        x, D = simulate(h, f)
        e = x[1:4, -1] - target[1:]
        errors.append(float(max(abs(e))))
        if errors[-1] < 2e-9:
            break
        grad = D[1:4, : W.shape[0]] @ W
        da = -W @ np.linalg.lstsq(grad, e, rcond=1e-9)[0]
        h = rebuild(a, h, h.accel + da.reshape(-1, n).T)
    if errors[-1] > 1e-7 or x[0, -1] <= 0:
        raise ArithmeticError("Unclosed wheel revision")
    p = Program.from_proposal(h, r, a.ids)
    validate(a, p, False)
    return h, p, errors
