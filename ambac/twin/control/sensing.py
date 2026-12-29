"""Measurements visible to a flight skill. No plant or simulator write handle."""

from dataclasses import dataclass

import numpy as np

from .gate import ControlError
from .packet import frozen


@dataclass(frozen=True)
class Observation:
    # Linear quantities here are in AMBAC's translating integration frame.
    attitude: np.ndarray
    omega: np.ndarray
    com: np.ndarray
    velocity: np.ndarray
    q: np.ndarray
    dq: np.ndarray
    disabled: tuple
    touches: tuple

    @classmethod
    def read(cls, d, *, disabled=(), touches=()):
        values = (
            d.qpos[3:7],
            d.qvel[3:6],
            d.subtree_com[1],
            d.subtree_linvel[1],
            d.qpos[7:],
            d.qvel[6:],
        )
        if not all(np.isfinite(v).all() for v in values):
            raise ControlError("Nonfinite state observation")
        return cls(
            *(frozen(v, v.shape) for v in values), tuple(sorted(disabled)), tuple(map(tuple, touches))
        )

    def clear(self, req, rig):
        lo, hi = rig.range
        guard = 0.02 if req.self_contact == "allow" else 1e-7
        return bool(
            abs(np.linalg.norm(self.attitude) - 1) < 1e-6
            and (self.q >= lo - guard).all()
            and (self.q <= hi + guard).all()
            and (req.emergency or (abs(self.dq) <= rig.speed * 1.00001).all())
        )

    def export(self, time_s, cruise):
        return dict(
            attitude_wxyz=self.attitude.tolist(),
            omega_body_rad_s=self.omega.tolist(),
            com_m=(self.com + time_s * cruise).tolist(),
            velocity_m_s=(self.velocity + cruise).tolist(),
            joint_rad=self.q.tolist(),
            joint_rad_s=self.dq.tolist(),
            disabled=list(self.disabled),
            touches=self.touches,
        )
