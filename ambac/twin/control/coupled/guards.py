"""Generate local collision cuts and block masks. These are proposal aids only."""

from copy import copy

import mujoco as mj
import numpy as np

from ...ms_aperture import fired, replay
from ...ms_comparison import ASSETS
from ...ms_trim_mesh import mesh
from .transcribe import curve


def samples(plan, n=16):
    k = np.repeat(np.arange(len(plan.dt)), n)
    s = np.tile(np.arange(n) / n, len(plan.dt))[:, None]
    q = curve(
        plan.joints.T[k], plan.rates.T[k], plan.accel.T[k], plan.accel.T[k + 1], plan.dt[k, None], s
    )[0]
    return np.vstack([q, plan.joints[:, -1]])


def plumes(k, req, r, plan, ids, mask, n=16):
    q = samples(plan, n)
    t = np.arange(len(q), dtype=float) / n
    z = dict(qpos=np.column_stack([np.zeros((len(q), 7)), q]), u=np.zeros((len(q), r.ng)), t=t)
    z["u"][:-1, ids] = np.repeat(plan.force.T, n, axis=0)
    audit = req.craft.audit(q, fired(z["u"]))
    skin = replay(req.craft.plant, mesh(ASSETS, k), z, [])
    bad = set(x.split("/")[0] for x in audit["plume"])
    for name in bad:
        mask[np.flatnonzero(ids == r.names.index(name))[0], :] = 0
    for pair, obj in skin["hits"].items():
        name = pair.split("/")[1]
        i = np.flatnonzero(ids == r.names.index(name))[0]
        a = max(0, int(np.ceil(obj["first_s"])) - 1)
        b = int(obj["last_s"]) + 1
        mask[i, a:b] = 0

    return bool(bad or skin["hits"])


class Walls:
    def __init__(self, rig, N):
        m = self.m = copy(rig.m)
        self.d = mj.MjData(m)
        m.pair_margin[:] = 0.08
        self.lines = [[] for _ in range(N)]

    def find(self, plan, n=16, buffer=0.035):
        m, d = self.m, self.d
        ja, jb = [np.zeros((3, m.nv)) for i in (0, 1)]
        Q = samples(plan, n)
        key = {}

        for j, q in enumerate(Q):
            d.qpos[7:] = q
            mj.mj_fwdPosition(m, d)
            if not d.ncon:
                continue
            k = min(j // n, len(self.lines) - 1)
            for c in d.contact:
                if c.dist >= 0.01:
                    continue
                for g, J in zip(c.geom, (ja, jb), strict=True):
                    mj.mj_jac(m, d, J, None, c.pos, m.geom_bodyid[g])
                row = c.frame[:3] @ (jb[:, 6:] - ja[:, 6:])
                if np.linalg.norm(row) < 1e-8:
                    continue
                off = row @ q + buffer - c.dist
                pair = k, *c.geom
                if pair not in key or c.dist < key[pair][0]:
                    key[pair] = (c.dist, row, off)
        for pair, (_dist, row, off) in sorted(key.items(), key=lambda e: -e[1][0]):
            lines = self.lines[pair[0]]
            if any(np.linalg.norm(row - a) < 0.01 and b >= off for a, b in lines):
                continue
            lines.append((row, off))

        return bool(key)

    def cuts(self):
        N = len(self.lines)
        n = self.m.nu
        norm = np.zeros((n * 4, N))
        offset = -np.ones((4, N))
        for i, lines in enumerate(self.lines):
            for j, (a, b) in enumerate(lines[-4:]):
                norm[j * n : (j + 1) * n, i] = a
                offset[j, i] = b
        return norm, offset
