"""A calibrated asymmetric landing response and swing-foot feedback."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np

from ..surface import sole_geometry


@dataclass(frozen=True)
class SwingProfile:
    preview_s: float
    final_height_m: float
    approach_m_s: float
    stiffness_BW_m: float
    damping_BW_s_m: float
    maximum_BW: float


@dataclass(frozen=True)
class LandingProfile(SwingProfile):
    speed_scale_m_s: float
    positive_limit_m: float
    negative_limit_m: float

    def placement(self, speed, deadband):
        limit = self.positive_limit_m if speed > 0 else -self.negative_limit_m
        return limit * np.tanh(max(0.0, abs(speed) - deadband) / self.speed_scale_m_s)


# The calibrated course always lands on the right and hands off to the left.
# Retain the shared chassis response for other bodies and the "shared" control.
PROFILES = {
    "zaku-rifle": LandingProfile(
        speed_scale_m_s=0.035,
        positive_limit_m=0.22,
        negative_limit_m=0.0,
        preview_s=0.21,
        final_height_m=0.02,
        approach_m_s=0.45,
        stiffness_BW_m=8.0,
        damping_BW_s_m=0.15,
        maximum_BW=0.45,
    )
}
# Both loaded configurations share the same lower-body geometry and
# right-to-left handoff. The old ideal-state comparison stays unchanged.
SENSOR_PROFILES = PROFILES | {"zaku-launcher": PROFILES["zaku-rifle"]}
# The step after landing only needs clearance until the next scheduled support.
FOLLOW = {
    "zaku-launcher": SwingProfile(
        preview_s=0.38,
        final_height_m=0.0,
        approach_m_s=0.45,
        stiffness_BW_m=8.0,
        damping_BW_s_m=0.15,
        maximum_BW=0.18,
    )
}


class SwingFoot:
    """A virtual vertical force projected onto the floating body's hinge axes.

    Derive foot clearance from calibrated geometry and current measured poses.
    Do not apply any force to the world, the floating base or the contact.
    """

    def __init__(self, m, profile, foot, *, count, dt, weight, until=None):
        self.profile = profile
        sole, self.half, _ = sole_geometry(m)
        self.local = sole[foot]
        self.link = m.body("foot_" + "lr"[foot]).id
        self.jacobian = np.empty((3, m.nv))
        self.log = np.zeros((count, 4))
        self.weight = weight
        self.end = (count - 1) * dt if until is None else until
        self.dt = dt

    def command(self, i, m, d, tau, triggered):
        profile = self.profile
        remaining = self.end - i * self.dt
        if not triggered or remaining > profile.preview_s or remaining < 0:
            return tau
        R = d.xmat[self.link].reshape(3, 3)
        edge = R[:, :2] @ (np.sign(R[2, :2]) * self.half)
        point = d.xpos[self.link] + R @ self.local - edge
        mj.mj_jac(m, d, self.jacobian, None, point, self.link)
        vertical = self.jacobian[2]
        speed = vertical @ d.qvel
        height = profile.final_height_m + profile.approach_m_s * remaining
        response = profile.stiffness_BW_m * (height - point[2]) - profile.damping_BW_s_m * (
            profile.approach_m_s + speed
        )
        force = min(profile.maximum_BW, max(0.0, response))
        self.log[i] = (1, point[2], speed, force)
        return tau + vertical[6:] * (self.weight * force) if force else tau
