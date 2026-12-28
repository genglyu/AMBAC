"""Load-sharing controller for a tethered MSN-02 forearm.

No task-space force is injected. The only free-flight controls of the
forearm are four throttles, their local directions, and one reel drive.
"""

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import BPoly
from scipy.spatial.transform import Rotation

from .common import D2R, unit
from .flight import PERIOD
from .ms_module import CAP, trim
from .vector import clips


@dataclass(frozen=True)
class Experiment:
    sides: str = "lr"
    pose: tuple = (51.0, 21.0, -6.0)
    kick: float = 16000.0
    centering: float = 1.0
    anchor_depth: float = 0.32
    stiffness: float = 200000.0
    damping: float = 6500.0
    drum_kg: float = 260.0
    drive_limit: float = 26000.0
    reel_speed: float = 4.0
    length_limit: float = 36.0
    tension_limit: float = 24000.0
    wire_radius: float = 0.015
    free_tension: float = 20.0
    pull: float = 3000.0
    start_range: float = 9.0
    distance: float = 24.0
    offset: float = 1.0
    align_s: float = 2.0
    end_range: float = 8.6
    arrival: float = 0.42
    outward: float = 11.0
    dwell: float = 1.6
    inward: float = 12.0
    gimbal: float = 32.0
    spread: float = 27.0
    reserve: float = 0.05
    slew: float = 45.0
    mother: str = "feedforward"  # off, attitude, feedback, feedforward
    drive: str = "main"  # fixed, main, deploy
    hand: str = "corridor"  # corridor, steer, parked, fixed, cold
    reel: str = "controlled"
    collar: bool = True
    disabled: tuple = ()
    timeout: float = 85.0

    def __post_init__(self):
        if not isinstance(self.disabled, (tuple, list)) or any(
            not isinstance(k, str) for k in self.disabled
        ):
            raise ValueError("Expected a list of failed valves")
        if type(self.collar) is not bool:
            raise ValueError("The capture collar flag must be a boolean")
        for key, x in vars(self).items():
            if key not in {
                "sides",
                "pose",
                "mother",
                "drive",
                "hand",
                "reel",
                "collar",
                "disabled",
            } and (not isinstance(x, (float, int)) or isinstance(x, bool) or not np.isfinite(x)):
                raise ValueError("Expected a finite number for " + key)
        if self.sides not in ("l", "r", "lr") or self.mother not in (
            "off",
            "attitude",
            "feedback",
            "feedforward",
        ):
            raise ValueError("Bad selection of sockets or carrier control")
        if self.hand not in ("corridor", "steer", "parked", "fixed", "cold") or self.drive not in (
            "fixed",
            "main",
            "deploy",
        ):
            raise ValueError("Unknown steering mode")
        if self.reel not in ("controlled", "free", "constant"):
            raise ValueError("Unknown reel control")
        # The visible inner ring is deeper, but the first triangle on
        # the centreline is only 383.55 mm from the mouth in this GLB.
        if not 0.30 <= self.anchor_depth <= 0.383 - self.wire_radius or not 0 < self.wire_radius < 0.04:
            raise ValueError("Fairlead must fit inside the measured bore")
        if not 0.0 <= self.centering <= 1.0:
            raise ValueError("Bad impulse position")
        if not 0 <= self.free_tension < self.tension_limit or not 0 < self.pull < self.tension_limit:
            raise ValueError("Bad reel bias")
        if not 0 <= self.spread <= self.gimbal <= 35 or not 0 < self.slew <= 180:
            raise ValueError("Bad vane limit")
        if not 0.0 <= self.reserve <= 0.25:
            raise ValueError("Bad pointing corridor")
        if (
            not 1.0
            < min(self.end_range, self.start_range)
            <= max(self.end_range, self.start_range)
            < self.distance
        ):
            raise ValueError("Bad flight corridor")
        if not 0.0 <= self.align_s < self.inward or self.align_s * 0.5 >= self.outward:
            raise ValueError("Leave time for the lateral motion")
        if (
            min(
                self.stiffness,
                self.drum_kg,
                self.drive_limit,
                self.reel_speed,
                self.length_limit,
                self.outward,
                self.dwell,
                self.inward,
                self.kick,
                self.arrival,
                self.timeout,
            )
            <= 0
            or self.damping < 0
        ):
            raise ValueError("Bad drive parameters")
        if (
            not isinstance(self.pose, (list, tuple))
            or len(self.pose) != 3
            or not all(
                isinstance(x, (float, int)) and not isinstance(x, bool) and np.isfinite(x)
                for x in self.pose
            )
        ):
            raise ValueError("Expected three joint angles per arm")


def cross(a, b):
    """Tiny single-vector cross product for the MuJoCo stage callback."""
    x, y, z = a
    u, v, w = b
    return np.array([y * w - z * v, z * u - x * w, x * v - y * u])


def line_force(extension, rate, k, c):
    """Tension and power dissipated in a unilateral Kelvin-Voigt line.

    Taper the dashpot over 2 mm to avoid a jump as the line becomes taut.
    A shortening cable never pushes, even at large negative extension rate.
    """
    if extension <= 0.0:
        return 0.0, 0.0
    elastic = k * extension
    tension = max(0.0, elastic + c * min(1.0, extension / 0.002) * rate)
    return tension, (tension - elastic) * rate


def smooth(t):
    x = min(1.0, max(0.0, t))
    return x * x * (3.0 - 2.0 * x)


class Route:
    """C2 extension, station keeping and return, followed by a dark approach."""

    def __init__(self, cfg, mass):
        c = cfg
        speed = c.kick / mass
        self.start = t0 = round(c.start_range / speed / PERIOD) * PERIOD
        self.hold = t1 = t0 + c.outward
        self.retract = t2 = t1 + c.dwell
        self.end = t3 = t2 + c.inward
        acceleration = -c.free_tension / mass
        p0 = speed * t0 + 0.5 * acceleration * t0 * t0
        v0 = speed + acceleration * t0
        points = [
            [[p0, 0.0], [v0, 0.0], [0.0, 0.0]],
            [[c.distance, c.offset], [0.0, 0.0], [0.0, 0.0]],
            [[c.distance, c.offset], [0.0, 0.0], [0.0, 0.0]],
            [[c.end_range, 0.0], [-c.arrival, 0.0], [0.0, 0.0]],
        ]
        spline = BPoly.from_derivatives([t0, t1, t2, t3], points)
        self.plan = (spline, spline.derivative(), spline.derivative(2))
        # Clear the edge of the carrier before slewing sideways. Return to
        # the centreline early, while the outward exhaust is still clear.
        self.depart = t0 + 0.5 * c.align_s
        self.align = t3 - c.align_s
        side = BPoly.from_derivatives(
            [self.depart, t1, t2, self.align],
            [[0.0, 0.0, 0.0], [c.offset, 0.0, 0.0], [c.offset, 0.0, 0.0], [0.0, 0.0, 0.0]],
        )
        self.lateral = (side, side.derivative(), side.derivative(2))

    def reference(self, t):
        return [
            np.array([a(t)[0], b(t) if self.depart < t < self.align else 0.0])
            for a, b in zip(self.plan, self.lateral, strict=True)
        ]

    def phase(self, t):
        return ("out", "boost", "hold", "return", "coast")[
            sum(t >= a for a in (self.start, self.hold, self.retract, self.end))
        ]


class Vane:
    """Differential steering of four independently supplied rectangular outlets.

    Pick opposing diagonals as a clear exhaust pattern. Solve the full local
    wrench using the null space to stay near that pattern. After limiting the
    actual vane slew, solve once more for individual nonnegative throttles.
    """

    def __init__(self, side, arms, B, cfg):
        self.cfg = cfg
        self.inner = 2 if side == "l" else 0
        self.n = n = B[:3, 0]
        ex = unit(np.array([-n[2], 0.0, n[0]]))
        self.basis = np.array([ex, cross(ex, n)])
        self.arms = arms
        self.trim = trim(B)
        action = np.vstack(
            (np.tile(np.eye(3), 4), np.cross(arms[:, None, :], np.eye(3)).reshape(12, 3).T)
        )
        self.A = action
        self.inverse = np.linalg.pinv(action)
        pattern = np.array([[1.0, 1.0], [1.0, 1.0], [-1.0, -1.0], [-1.0, -1.0]])
        if cfg.pose[0] >= 0.0:
            pattern = pattern[[2, 0, 0, 2]] * [1.0, -1.0]
        if side == "r":
            pattern = pattern[[2, 1, 0, 3]] * [1.0, -1.0]
        self.pattern = pattern
        self.set_spread(cfg.spread)
        self.start = self.end = np.zeros((4, 2))
        self.levels = np.zeros(4)
        self.speed = np.full(4, cfg.slew * D2R * PERIOD)
        self.radius = np.full(4, np.tan(cfg.gimbal * D2R))
        phi = np.arange(12) * np.pi / 6.0
        self.spokes = np.vstack((np.zeros(2), np.c_[np.cos(phi), np.sin(phi)]))

    def set_spread(self, angle):
        """Change the allocator preference only. Preserve measured actuator states."""
        if not 0.0 <= angle <= self.cfg.gimbal:
            raise ValueError("Pre-deflection exceeds the physical vane limit")
        self.bias = -np.tan(angle * D2R) * self.pattern / np.sqrt(2.0)

    def corridor(self, exact, w, d):
        """Constrain reaction slopes near each clear diagonal at short range.

        Positive combinations within a nozzle are just a numerical search
        over the local cone, not multiple physical jets. The four new axes
        are subsequently rate limited and the four real loads refitted.
        """
        from scipy.optimize import nnls

        radius = np.full(4, np.clip(0.015 + 0.016 * (d - 8.5), 0.012, 0.19))
        radius[np.arange(4) != self.inner] += self.cfg.reserve
        allowed = self.bias[:, None] + radius[:, None, None] * self.spokes
        allowed *= np.minimum(
            1.0, self.radius[:, None] / np.maximum(np.linalg.norm(allowed, axis=-1), 1.0e-12)
        )[:, :, None]
        rays = self.n + allowed @ self.basis
        matrix = (np.eye(4)[:, None, :, None] * rays[:, :, None, :]).reshape(-1, 12).T
        rhs = np.r_[w, 0.025 * exact]
        B = np.vstack((self.A @ matrix, 0.025 * matrix))
        levels = nnls(B, rhs, maxiter=500)[0]
        return (matrix @ levels).reshape(4, 3)

    def axes(self, h):
        u = self.start + h * (self.end - self.start)
        v = self.n + u @ self.basis
        return v / np.sqrt(1.0 + np.sum(u * u, axis=1, keepdims=True))

    def allocate(self, force=None, moment=None, *, rest=False, distance=None):
        c = self.cfg
        self.start = self.end.copy()
        self.levels.fill(0.0)
        target = self.bias.copy()
        lit = force is not None and c.hand != "cold" and force @ self.n > 1.0
        if c.hand in ("fixed", "cold") or rest:
            target.fill(0.0)
        if lit:
            w = np.r_[force, moment]
            power = force @ self.n
            seed = (self.n + target @ self.basis) * self.trim[:, None] * power
            exact = seed.ravel() + self.inverse @ (w - self.A @ seed.ravel())
            forces = exact.reshape(4, 3)
            if c.hand == "corridor":
                forces = self.corridor(exact, w, distance)
            axial = forces @ self.n
            if c.hand in ("steer", "corridor"):
                goal = forces @ self.basis.T / np.maximum(axial[:, None], 1.0e-8)
                goal[axial < 1.0e-7] = self.bias[axial < 1.0e-7]
                target = clips(goal, self.radius)
        self.end = self.start + clips(target - self.start, self.speed)
        if lit:
            n = self.axes(0.5)
            H = np.vstack((n.T, np.cross(self.arms, n).T))
            # Tikhonov term only selects a load split in near-singular cases.
            B = np.vstack((H, np.eye(4) * 0.055))
            rhs = np.r_[w, np.linalg.norm(forces, axis=1) * 0.055]
            throttle = np.linalg.lstsq(B, rhs, rcond=None)[0]
            if throttle.min() < 0.0 or throttle.max() > CAP:
                from scipy.optimize import lsq_linear

                throttle = lsq_linear(B, rhs, bounds=(0.0, CAP), method="bvls").x
            self.levels = np.clip(throttle, 0.0, CAP)


def guidance(hand, t, sensor):
    """Calculate requested tension and the remaining local nozzle wrench."""
    c = hand.cfg
    guide = hand.route
    th = t + 0.5 * PERIOD
    n = hand.direction
    mass = hand.mass
    u = hand.jet
    T = c.free_tension
    a = 0.0
    if th < 0.7:
        T += 800.0 * (1.0 - smooth(th / 0.7))
    if not (guide.start <= th < guide.end) or hand.caught:
        u.allocate(rest=th >= guide.end)
    else:
        aim, rate, accel = (hand.plane @ v for v in guide.reference(th))
        position = hand.initial + aim
        a0 = accel + 1.6 * (rate - hand.vel) + 0.64 * (position - hand.pos)
        a = float(n @ a0)
        ramp = smooth((th - guide.start) / 1.2) * smooth((guide.end - th) / 1.6)
        T += (c.pull + max(0.0, -mass * a)) * ramp
        error = Rotation.from_matrix(hand.R.T @ hand.mount).as_rotvec()
        alpha = 1.5 * error - 2.5 * hand.omega
        angular = hand.I @ alpha + cross(hand.omega, hand.I @ hand.omega)
        rope = hand.R.T @ sensor.direction * sensor.T
        force = hand.R.T @ (mass * a0) + rope
        moment = angular + cross(hand.eye, rope)
        u.allocate(force, moment, distance=sensor.axial)
    if c.reel == "constant":
        T = c.pull if th >= guide.retract else 0.0
    if c.reel == "free":
        T = 0.0
    if hand.caught:
        T = 0.0
    hand.pull = min(c.tension_limit, T)
    hand.accel = a
