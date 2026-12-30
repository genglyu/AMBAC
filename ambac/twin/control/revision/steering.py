"""Small closed-speed wheel maneuvers from observed relative attitude.

The limb reference and all valve levels remain unchanged. The rotation of the
wheels can accumulate because their absolute phases are cyclic coordinates.
"""

from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from ...flight import PERIOD
from ..coupled.correct import model, simulate
from ..coupled.dynamics import body, fdyn
from ..economy.plant import TICKS, momentum
from ..economy.shoot import rebuild
from ..packet import frozen
from .models import proposal


def preview(estimate, program):
    rig, ids = estimate.rig, estimate.ids
    n, m = rig.m.nu, len(ids)
    f = fdyn(body(rig, ids), n, m)
    plan = rebuild(estimate, proposal(estimate, program), program.ddq)
    x, _ = simulate(plan, model(f, n, m), diff=False)
    if not np.isfinite(x).all() or np.max(abs(np.linalg.norm(x[:4], axis=0) - 1)) > 1e-6:
        raise ArithmeticError("Invalid rehearsal")
    return x


def polynomial(u):
    return u**3 * (10 + u * (-15 + 6 * u)), 30 * (u * (1 - u)) ** 2, 60 * u * (1 - u) * (1 - 2 * u)


class Terminal:
    """Apply one or more bounded phase changes; velocity and acceleration join at zero."""

    def __init__(self, estimate, forecast, indices=(13, 15, 16)):
        edges = np.r_[0, np.cumsum(TICKS)]
        marks = [int(edges[i]) for i in indices] + [int(edges[-1])]
        self.targets = {
            t: (forecast[:, idx], end)
            for t, idx, end in zip(marks[:-1], indices, marks[1:], strict=True)
        }
        _, mat = momentum(estimate.rig.m, estimate.start)
        self.K = mat[:, :3] / estimate.inertia
        self.acceleration = estimate.rig.effort[-3:] / estimate.inertia
        self.history = []
        self.start = self.end = 0
        self.phase = np.zeros(3)
        self.change = np.zeros(3)

    def update(self, tick, angles, rates):
        if tick not in self.targets:
            return
        x, end = self.targets[tick]
        expected = Rotation.from_quat(x[:4], scalar_first=True)
        observed = Rotation.from_quat(angles[:4], scalar_first=True)
        rel = observed.inv() * expected
        error = rel.as_rotvec()
        delta = rel.apply(x[4:7]) - rates[:3]
        # Compensate only the estimated tail drift, reassess at the next knot.
        dt = (end - tick) * PERIOD
        correction = -self.K @ (error + 0.6 * dt * delta)
        # Bound the *increment*, then verify total actuator loads independently.
        bound = 0.10 * self.acceleration * dt * dt / (10 / np.sqrt(3))
        self.phase += self.change
        self.change = np.clip(correction, -bound, bound)
        self.start = tick
        self.end = end
        self.history.append(
            dict(
                tick=tick,
                end=end,
                angle_deg=np.rad2deg(error).tolist(),
                rate_deg_s=np.rad2deg(delta).tolist(),
                offset_rad=self.change.tolist(),
            )
        )

    def apply(self, tick, motion):
        if tick >= self.end:
            return motion
        if tick < self.start:
            raise ValueError("Out-of-order wheel command")
        u = (tick - self.start + np.linspace(0, 1, len(motion.q))) / (self.end - self.start)
        duration = (self.end - self.start) * PERIOD

        def add(values, step, offset=0):
            corrected = values.copy()
            corrected[:, -3:] += step[:, None] * self.change + offset
            return frozen(corrected, values.shape)

        q, v, a = polynomial(u)
        return replace(
            motion,
            q=add(motion.q, q, self.phase),
            dq=add(motion.dq, v / duration),
            ddq=add(motion.ddq, a / duration**2),
        )
