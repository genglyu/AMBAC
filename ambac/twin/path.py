"""Smooth long-range manoeuvres in a common inertial frame.

Parametrize the acceleration direction rather than dividing by the vanishing
endpoint acceleration. The reference describes the *system COM*. Body and
joint references are tracked through actuator forces during the rollout.
"""

from dataclasses import dataclass

import numpy as np
from scipy.integrate import cumulative_simpson
from scipy.interpolate import make_interp_spline
from scipy.spatial.transform import Rotation

from . import fleet
from .common import D2R

TAU = 2 * np.pi


def rest_spline(t, v):
    zero = np.zeros(v.shape[1:])
    side = [(1, zero), (2, zero)]
    return make_interp_spline(t, v, k=5, bc_type=(side, side))


def angles(ang, dang, ddang, axes):
    """Product of rotations plus body angular velocity and acceleration."""
    n = len(ang)
    R = Rotation.identity(n)
    w = np.zeros((n, 3))
    alpha = w.copy()
    for i, e in enumerate(np.eye(3)[list(axes)]):
        step = Rotation.from_rotvec(ang[:, i, None] * e)
        relative = dang[:, i, None] * e
        w = step.inv().apply(w)
        alpha = step.inv().apply(alpha) - np.cross(relative, w) + ddang[:, i, None] * e
        w += relative
        R = R * step
    return R, w, alpha


def ready(key="rx78"):
    """Start from the installed joint frame, including the individual foot tilt."""
    return D2R * np.asarray(fleet.read(key, "physics")["reference_pose_deg"])


def shape(key, u, extent=1.0, arms=1.0, bias=None, *, shared=False):
    """Two C² coupled strokes. Angles are relative to the ideal straight pose."""
    h = np.sin(TAU * u)[:, None]
    b = np.sin(2 * TAU * u)[:, None]
    c = (1 - np.cos(TAU * u))[:, None] * 0.5
    z = key == "zaku" and not shared
    rig = fleet.read(key, "physics")
    initial = np.array(rig["reference_pose_deg"], dtype=float)
    if bias is not None:
        initial += bias
    # Account for the whole cycle, independently of the samples requested.
    # Both sines are in [-1, 1], and c in [0, 1]. Scale each axis once,
    # without clipping individual samples or breaking the C² reference.
    sine = np.array(
        [8, 1, 3, -8, -7, 2, -3, 6] + ([-6, 0, 0, 11, 0, -6] * 2 if z else [-5, 0, 0, 12, 0, 8] * 2)
    )
    second = np.array([-3, 4, 0, 3, 2, -3, 0, -6, 2, 2, 2, -2, -3, 1, -2, -2, -2, 2, 3, -1])
    lift = np.array([4, 4, 0, 8, 2, 4, 0, -3, 0, 1, -3, 0, 0, 0, 0, 1, 3, 0, 0, 0])
    gain = np.array([arms] * 8 + [extent] * 12)
    radius = np.abs(gain) * (np.abs(sine) + np.abs(second))
    low, high = np.asarray([j["limits_deg"] for j in rig["joints"]]).T
    if np.any(initial < low) or np.any(initial > high):
        raise ValueError("Posture outside joint range")
    scale = np.minimum(
        (initial - low) / np.maximum(radius - np.minimum(gain * lift, 0), 1e-12),
        (high - initial) / np.maximum(radius + np.maximum(gain * lift, 0), 1e-12),
    )
    stroke = gain * (h * sine + b * second + c * lift)
    q = D2R * (initial + stroke * np.minimum(1, 0.95 * scale))
    return q


@dataclass(frozen=True)
class Course:
    length: float = 84.0
    turns: int = 2
    side: float = 0.40
    wave: float = 0.08
    bank: float = 7.0
    tilt: float = 0.0
    steer: float = 1.0
    arms: float = 1.0
    fixed: bool = False
    correction: float = 0.0
    bearing: float = -20.0
    climb: float = 8.0
    lateral: float = 0.0
    posture: tuple | None = None
    bow: float = 0.0
    face: tuple | None = None
    weave: bool = False
    shared: bool = False
    deploy: float = 0.0

    def __post_init__(self):
        if not (
            0.0 < self.length < 1.0e4
            and self.turns in (1, 2, 3, 4)
            and np.isfinite(
                [
                    self.side,
                    self.wave,
                    self.bank,
                    self.steer,
                    self.tilt,
                    self.arms,
                    self.correction,
                    self.bearing,
                    self.climb,
                    self.lateral,
                    self.bow,
                ]
            ).all()
        ):
            raise ValueError("Invalid course")
        for v, n in [(self.face, 3), (self.posture, 20)]:
            if v is not None and (np.shape(v) != (n,) or not np.isfinite(v).all()):
                raise ValueError("Invalid pose parameters")
        if self.turns > 1 and abs(self.side) < 1.0e-4:
            raise ValueError("Repeated arc requires nonzero sideways velocity")
        if not 0.0 <= self.deploy <= 0.5 or (self.deploy and not self.fixed):
            raise ValueError("Deploy a specified posture over up to half the route phase")


@dataclass
class Ref:
    p: np.ndarray
    v: np.ndarray
    a: np.ndarray
    R: Rotation
    w: np.ndarray
    alpha: np.ndarray
    q: np.ndarray
    dq: np.ndarray
    ddq: np.ndarray

    def __getitem__(self, i):
        return Ref(*(v[i] for v in vars(self).values()))


class Path:
    def __init__(self, key, course=Course()):
        self.key = key
        self.course = course
        s = np.linspace(0.0, 1.0, 4001)
        u = s - np.sin(TAU * s) / TAU
        k = course.turns
        phi = TAU * k * u
        v = self.velocity(phi)
        path = cumulative_simpson(v, x=s, axis=0, initial=0.0)
        total = cumulative_simpson(np.linalg.norm(v, axis=1), x=s, initial=0.0)
        self.factor = course.length / total[-1]
        self.basis = Rotation.from_euler("ZY", [course.bearing, -course.climb], degrees=True)
        self.position = rest_spline(s, self.factor * self.basis.apply(path))
        self.arc = rest_spline(s, total * self.factor)
        leg = shape(key, u, course.steer, course.arms, course.posture, shared=course.shared)
        if course.fixed:
            leg[:] = leg[0]
        if course.deploy:
            # Begin and end at ready. Use the same symmetric ramp on each
            # side of the central plateau, with zero speed and acceleration.
            t = np.minimum(np.minimum(s, 1.0 - s) / course.deploy, 1.0)
            h = t**3 * (10 + t * (6 * t - 15))
            home = ready(key)
            leg = home + h[:, None] * (leg - home)
        self.q = rest_spline(s, leg)
        side = np.arctan(course.side * np.sin(phi / k) + course.wave * np.sin(2 * phi))
        heading = phi
        if course.weave:
            # Consecutive signed reversals, with no zero of both horizontal
            # and vertical acceleration components. atan2 must be unwrapped.
            heading = np.unwrap(np.arctan2(np.cos(2 * phi), np.cos(phi)))
            side = np.arctan2(
                course.side * np.sin(phi / k) + course.wave * np.sin(2 * phi),
                np.hypot(np.cos(2 * phi), np.cos(phi)),
            )
        # The body pitches with the two principal thrust directions. A
        # lateral tilt gives the inertial acceleration its third component.
        roll = D2R * course.bank * np.sin(TAU * u)
        beta = D2R * (
            (45.0 if course.shared else (59.0 if key == "zaku" else 36.0))
            + course.bow * (1.0 - np.cos(TAU * u)) * 0.5
            + course.tilt
            + course.correction * np.cos(TAU * u)
            + (5.0 if key == "zaku" and not course.shared else 6.0) * course.steer * np.sin(TAU * u)
        )
        self.rot = rest_spline(
            s, np.column_stack([heading, -side, roll, D2R * course.lateral * np.ones_like(u), -beta])
        )
        if course.face is not None:
            self.hold = Rotation.from_euler("ZYX", course.face, degrees=True)
        self.gates = np.array([np.interp(t, u, s) for t in np.linspace(0.0, 1.0, k * 4 + 1)])

    def velocity(self, phi):
        c = self.course
        y = c.side * c.turns * (1 - np.cos(phi / c.turns)) + 0.5 * c.wave * (1 - np.cos(2 * phi))
        return np.column_stack([0.5 * np.sin(2 * phi) if c.weave else 1 - np.cos(phi), y, np.sin(phi)])

    def sample(self, t, T):
        t = np.atleast_1d(t)
        s = np.clip(t / T, 0, 1)
        phi = TAU * self.course.turns * (s - np.sin(TAU * s) / TAU)
        d = TAU * self.course.turns * (1 - np.cos(TAU * s))
        p = self.position(s)
        v = self.basis.apply(self.velocity(phi)) * (self.factor / T)
        a = self.basis.apply(
            np.column_stack(
                [
                    np.cos(2 * phi) if self.course.weave else np.sin(phi),
                    self.course.side * np.sin(phi / self.course.turns)
                    + self.course.wave * np.sin(2 * phi),
                    np.cos(phi),
                ]
            )
            * d[:, None]
        ) * (self.factor / T**2)
        R, w, alpha = angles(self.rot(s), self.rot(s, 1) / T, self.rot(s, 2) / T**2, (1, 0, 2, 0, 1))
        q, dq, ddq = (self.q(s, i) / T**i for i in range(3))
        R = self.basis * R
        if self.course.face is not None:
            R = self.hold * Rotation.identity(len(s))
            w.fill(0.0)
            alpha.fill(0.0)
        return Ref(p, v, a, R, w, alpha, q, dq, ddq)


def demand(rig, ref):
    return rig.at(ref.q, ref.dq, ref.ddq, ref.w, ref.alpha, ref.R.inv().apply(ref.a))


def evaluate(rig, path, T=40.0, n=151):
    """Because all accelerations scale as 1/T², a load factor gives a time bound."""
    ref = path.sample(np.linspace(0.0, T, n), T)
    if np.min(ref.q - rig.range[0]) < 0 or np.min(rig.range[1] - ref.q) < 0:
        raise ValueError("Joint range")
    peak = np.empty(n)
    for i in range(n):
        _, peak[i] = rig.allocate(demand(rig, ref[i]), peak=True)
    speed = np.max(abs(ref.dq) / rig.speed, axis=1)
    return T * np.maximum(np.sqrt(peak), speed)


def schedule(rig, path, *, n=401, headroom=0.20, period=0.04):
    if not 0 <= headroom < 1:
        raise ValueError("Reserve must be a fraction")
    seconds = evaluate(rig, path, n=n).max() / np.sqrt(1 - headroom)
    return float(period * np.ceil(seconds / period - 1e-10))
