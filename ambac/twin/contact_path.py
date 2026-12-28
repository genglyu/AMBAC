"""Find unloaded, zero-momentum strokes when the direct arm swing contacts.

Probe the actual joint tree in each direction. Then constrain the geometric
phase search with separating planes updated from paired MuJoCo witnesses.
Every resulting candidate must still pass independent collision, torque and
forward-integration checks in the state solver.
"""

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .common import D2R
from .cycle import functions
from .morph_loop import SEEDS, Repeat, solve
from .slew import Stroke


def corridor(inv, fraction=0.85):
    """Restrict joint directions that actually contact before a hard stop."""
    r = inv.rig
    m = r.m
    q0 = inv.q0
    d = mj.MjData(m)
    d.qpos[7:] = q0
    mj.mj_fwdPosition(m, d)
    if not m.npair or d.ncon:
        raise ArithmeticError("Contact-free initial posture with physical pairs required")
    bounds = r.range.copy()
    for i, pos in enumerate(q0):
        for end, stop in enumerate(r.range[:, i]):
            last = pos
            for angle in np.linspace(pos, stop, 1 + max(1, int(np.ceil(abs(stop - pos) / (0.9 * D2R)))))[
                1:
            ]:
                d.qpos[7 + i] = angle
                mj.mj_fwdPosition(m, d)
                if d.ncon:
                    bounds[end, i] = pos + fraction * (last - pos)
                    break
                last = angle
            d.qpos[7 + i] = pos
    return bounds


def witnesses(inv, poses, modes, buffer=0.02):
    """Project relative contact point velocities onto shape coefficients."""
    m = inv.rig.m
    d = mj.MjData(m)
    rows = {}
    B = functions(len(poses) - 1, modes)[0]
    ji = np.empty((3, m.nv))
    jj = ji.copy()
    for index, q in enumerate(poses):
        d.qpos[7:] = q
        mj.mj_fwdPosition(m, d)
        for contact in d.contact:
            g, h = contact.geom
            key = (int(g), int(h), index // 80)
            if key in rows and contact.dist >= rows[key][0]:
                continue
            mj.mj_jac(m, d, ji, None, contact.pos, m.geom_bodyid[g])
            mj.mj_jac(m, d, jj, None, contact.pos, m.geom_bodyid[h])
            normal = contact.frame[:3] @ (jj[:, 6:] - ji[:, 6:])
            if np.linalg.norm(normal) < 1.0e-8:
                continue
            plane = np.kron(B[index], normal)
            lower = normal @ (q - inv.q0) - contact.dist + buffer
            rows[key] = (contact.dist, plane, lower)
    return [v[1:] for v in rows.values()]


def guarded(inv, vec, seed, finish, limits, rounds=5):
    planes = []
    keys = None
    for _ in range(rounds):
        keys, poses = solve(
            inv, vec, seed, finish, preserve_start=True, corridor=limits, planes=planes, warm=keys
        )
        extra = witnesses(inv, poses, len(keys))
        if not extra:
            return keys, poses, len(planes)
        planes.extend(extra)
    raise ArithmeticError("Unresolved shape contacts")


def search(plant, inv, vec, flexible=True):
    """One free-end stroke, then closed cyclic alternatives if necessary."""
    limits = corridor(inv)
    choices = []
    tried = 0
    for n in (1, 2, 3, 4, 6, 8, 10, 12, 15, 18, 20, 24, 30, 40, 60):
        if choices and n > choices[0][1] * 1.5:
            break
        for seed in range(len(SEEDS)):
            tried += 1
            try:
                k, q, cuts = guarded(inv, vec / n, seed, n == 1 and flexible, limits)
                stroke = Stroke(inv.rig, inv.conn, k, Rotation.from_rotvec(vec / n), q0=inv.q0)
                if choices and n * stroke.T >= min(c[0] for c in choices):
                    continue
                gap = plant.clearance(q)
            except (ArithmeticError, ValueError):
                continue
            plan = stroke if n == 1 else Repeat(stroke, n)
            choices.append((plan.T, n, seed, plan, cuts, gap))
            if n == 1:
                break
    if not choices:
        raise ArithmeticError("No separated shape found")
    _, n, seed, plan, cuts, gap = min(choices, key=lambda z: z[0])
    return plan, dict(
        repeats=n,
        seed=seed,
        planes=cuts,
        clearance_m=gap,
        shape_trials=tried,
        corridor_deg=(limits / D2R).tolist(),
    )
