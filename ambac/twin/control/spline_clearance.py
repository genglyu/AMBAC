"""Near-contact guides for shape search on the registered MS mechanisms.

The single-arm field is a proposal aid. Symmetry, voxel resolution and an
arm held at rest all make it unsuitable as a two-arm collision verifier.
"""

from copy import copy
from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter, label, map_coordinates, spline_filter

from .gate import series_digest


class Contacts:
    def __init__(self, inverse):
        self.model = m = copy(inverse.rig.m)
        self.data = mj.MjData(m)
        self.home = inverse.q0
        self.jac = [np.empty((3, m.nv)) for _ in range(2)]
        m.pair_margin[:] = 0.08

    def penalty(self, controls, basis, buffer=0.05):
        """Relative separating velocity of two material points projected onto the contact normal."""
        m, d = self.model, self.data
        value = 0.0
        grad = np.zeros_like(controls)
        gap = np.inf
        for i, q in enumerate(self.home + basis @ controls):
            d.qpos[7:] = q
            mj.mj_fwdPosition(m, d)
            if not d.ncon:
                continue
            for c in d.contact:
                h = c.dist - buffer
                gap = min(gap, c.dist)
                if h >= 0:
                    continue
                for g, j in zip(c.geom, self.jac, strict=True):
                    mj.mj_jac(m, d, j, None, c.pos, m.geom_bodyid[g])
                row = c.frame[:3] @ (self.jac[1][:, 6:] - self.jac[0][:, 6:])
                value += 0.5 * h * h
                grad += np.outer(basis[i], row * h)
        return value, grad, gap


@dataclass
class Field:
    grid: tuple
    allowed: np.ndarray
    connected: np.ndarray
    home: np.ndarray
    coefficients: np.ndarray
    pitch: float

    @classmethod
    def build(cls, inv):
        m = copy(inv.rig.m)
        valid = (inv.rig.key == "zeong" and m.nu in (3, 6)) or (inv.rig.key == "ball" and m.nu == 3)
        if not valid or not m.npair:
            raise ValueError("A registered single-arm or two-arm mechanism is required")
        if m.nu == 6 and not np.allclose(inv.q0[:3], inv.q0[3:], rtol=0, atol=1.0e-10):
            raise ValueError("The arm field assumes symmetric starting joint angles")
        d = mj.MjData(m)
        home = np.rad2deg(inv.q0[:3])
        lo, hi = np.rad2deg(inv.rig.range)[:, :3]
        pitch = 1.5
        grid = tuple(
            np.arange(q - pitch * int((q - l) / pitch), h + 0.01, pitch)
            for l, q, h in zip(lo, home, hi, strict=True)
        )
        m.pair_margin[:] = 0.028
        free = np.zeros(tuple(map(len, grid)), dtype=bool)
        d.qpos[7:] = inv.q0
        for i, p in enumerate(np.deg2rad(grid[0])):
            d.qpos[7] = p
            for j, a in enumerate(np.deg2rad(grid[1])):
                d.qpos[8] = a
                for k, b in enumerate(np.deg2rad(grid[2])):
                    d.qpos[9] = b
                    mj.mj_fwdPosition(m, d)
                    free[i, j, k] = not d.ncon
        ids, _ = label(free)
        origin = tuple(int(np.argmin(abs(g - p))) for g, p in zip(grid, home, strict=True))
        if not free[origin]:
            raise ArithmeticError("No arm clearance at the initial pose")
        connected = ids == ids[origin]
        distance = distance_transform_edt(connected) - distance_transform_edt(~connected)
        smooth = spline_filter(gaussian_filter(distance, 0.85), order=3)
        return cls(grid, free, connected, inv.q0.copy(), smooth, np.deg2rad(pitch))

    def inventory(self):
        return dict(
            shape=list(self.connected.shape),
            spacing_deg=1.5,
            margin_m=0.028,
            free=int(self.allowed.sum()),
            connected=int(self.connected.sum()),
            field=series_digest(dict(free=self.allowed, connected=self.connected, home=self.home)),
        )

    def penalty(self, controls, basis, guard):
        """A distance in joint space (rad). The guard is not a physical separation."""
        lo = np.deg2rad([a[0] for a in self.grid])
        q = self.home + basis @ controls
        y = (q.reshape(-1, 3).T - lo[:, None]) / self.pitch

        def phi(y):
            return map_coordinates(self.coefficients, y, order=3, mode="nearest", prefilter=False)

        excess = np.minimum(0, phi(y) * self.pitch - guard)
        idx = excess < 0
        jac = np.zeros_like(y)
        if idx.any():
            eps = 0.003
            a = y[:, idx]
            jac[:, idx] = (
                np.array(
                    [(phi(a + d[:, None]) - phi(a - d[:, None])) / (2 * eps) for d in eps * np.eye(3)]
                )
                * excess[idx]
            )
        return 0.5 * excess @ excess, basis.T @ jac.T.reshape(q.shape)
