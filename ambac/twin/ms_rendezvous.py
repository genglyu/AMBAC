"""Free carrier in a turn, individually guided tethered forearms and moving sockets.

The only external forces are the existing, throttled nozzles. World-space
derivatives are references, never assignments to the integrated state.
"""

from dataclasses import dataclass, field, replace

import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import BPoly
from scipy.spatial.transform import Rotation

from .common import D2R
from .flight import PERIOD
from .ms_lines import assignment, monitor
from .ms_reel import Experiment, Route, cross, smooth
from .ms_tether import Coupled, reaction


@dataclass(frozen=True)
class Leg:
    # Coordinates of the hand COM relative to its rest COM, in its carrier
    # frame: axial, outboard, and the orthogonal upward direction.
    distance: float = 24.0
    outboard: float = 1.0
    lift: float = 1.0
    outward: float = 14.0
    dwell: float = 2.4
    inward: float = 14.0
    arrival: float = 0.53
    end_range: float = 9.4


@dataclass(frozen=True)
class Sortie:
    left: Leg = field(default_factory=Leg)
    right: Leg = field(default_factory=lambda: Leg(20.0, 0.7, -1.0, 12.0, 4.0, 16.0, 0.50, 9.7))
    # Main turn, then a gentle sustained acceleration and rotation through
    # the entire dark approach, capture and lock.
    first_v: tuple = (1.25, 0.58, 0.20)
    second_v: tuple = (0.54, -1.37, 0.41)
    slew_deg: tuple = (4.0, -6.0, 12.0)
    final_a: tuple | None = None
    final_rate: tuple = (0.24, -0.40, 0.70)
    knots: tuple = (7.8, 19.2, 32.0)
    pull: float = 12100.0
    guide: str = "intercept"
    assist: bool = True
    taper: float = 1.9
    stations: tuple | None = None
    reassign: bool = True

    def __post_init__(self):
        def triple(v):
            if (
                not isinstance(v, (tuple, list))
                or len(v) != 3
                or any(
                    isinstance(x, bool) or not isinstance(x, (float, int)) or not np.isfinite(x)
                    for x in v
                )
            ):
                raise ValueError("Expected three finite vector components")

        for v in (self.first_v, self.second_v, self.slew_deg, self.final_rate, self.knots):
            triple(v)
        if self.final_a is not None:
            triple(self.final_a)
        if self.stations is not None:
            if not isinstance(self.stations, (tuple, list)) or len(self.stations) != 2:
                raise ValueError("Two requested stations required")
            for v in self.stations:
                triple(v)
        if type(self.reassign) is not bool or type(self.assist) is not bool:
            raise ValueError("Expected a boolean routing or collar setting")
        if self.guide not in ("intercept", "chase"):
            raise ValueError("Unknown rendezvous mode")
        if not 0.0 < self.knots[0] < self.knots[1] < self.knots[2]:
            raise ValueError("Invalid turn times")
        for leg in (self.left, self.right):
            if not isinstance(leg, Leg):
                raise ValueError("Expected an independent route for each hand")
            if any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not np.isfinite(v)
                for v in (self.pull, self.taper, *vars(leg).values())
            ):
                raise ValueError("Bad route parameters")
            if not 0.0 < self.taper < leg.inward:
                raise ValueError("Bad release taper")


def curves(knots, data):
    spline = BPoly.from_derivatives(knots, data)
    return spline, spline.derivative(), spline.derivative(2)


def evaluate(splines, t):
    return tuple(p(t) for p in splines)


def body_rates(phi, velocity, acceleration):
    """Angular rates of exp(phi), including the time derivative of Jr."""
    x = float(phi @ phi)
    radial = float(phi @ velocity)
    if x < 1.0e-4:
        A = 0.5 - x / 24 + x * x / 720
        B = 1.0 / 6 - x / 120 + x * x / 5040
        dA = radial * (-1.0 / 12 + x / 180)
        dB = radial * (-1.0 / 60 + x / 1260)
    else:
        theta = np.sqrt(x)
        u = np.sin(theta) / theta
        A = (1.0 - np.cos(theta)) / x
        B = (1.0 - u) / x
        dA = (u - 2 * A) * radial / x
        dB = (A - 3 * B) * radial / x
    T = cross(phi, velocity)
    dT = cross(phi, acceleration)
    W = cross(phi, T)
    dW = cross(velocity, T) + cross(phi, dT)
    return velocity - A * T + B * W, acceleration - dA * T - A * dT + dB * W + B * dW


def rotation_boundary(phi, omega, alpha):
    zero = np.zeros(3)
    J = np.column_stack([body_rates(phi, d, zero)[0] for d in np.eye(3)])
    v = np.linalg.solve(J, omega)
    return [phi, v, np.linalg.solve(J, alpha - body_rates(phi, v, zero)[1])]


@dataclass
class Frame:
    p: np.ndarray
    v: np.ndarray
    a: np.ndarray
    R: np.ndarray
    w: np.ndarray
    alpha: np.ndarray

    def command(self, b, gain):
        # Body angular velocity in the actual rather than desired axes.
        D = b.R.T @ self.R
        wd = D @ self.w
        err = Rotation.from_matrix(D).as_rotvec()
        return (
            self.a + gain**2 * (self.p - b.pos) + 2 * gain * (self.v - b.vel),
            D @ self.alpha - cross(b.w, wd) + gain**2 * err + 2 * gain * (wd - b.w),
        )

    def carry(self, r, dr, ddr):
        """Convert a moving point's body-frame derivatives to inertial ones."""
        w = self.w
        return (
            self.p + self.R @ r,
            self.v + self.R @ (dr + cross(w, r)),
            self.a + self.R @ (ddr + 2 * cross(w, dr) + cross(self.alpha, r) + cross(w, cross(w, r))),
        )


class Path:
    def __init__(self, start, task):
        self.start = start
        self.knots = a, b, c = task.knots
        zero = np.zeros(3)
        # The integrated velocity, not a piecewise fit of positions, defines
        # the displacement. The tip's frame remains in motion after c.
        self.v = BPoly.from_derivatives(
            [a, b, c],
            [[zero, zero, zero], [task.first_v, zero, zero], [task.second_v, task.final_a, zero]],
        )
        self.p = self.v.antiderivative()
        self.a = self.v.derivative()
        self.tail_a = np.array(task.final_a)
        self.sweep = D2R * np.array(task.slew_deg)
        self.roll = D2R * np.array(task.final_rate)
        self.progress = curves([a, c], [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
        self.tail = curves([b, c], [[0.0, 0.0, 0.0], [(c - b) * 0.5, 1.0, 0.0]])

    def __call__(self, t):
        a, b, c = self.knots
        u = np.clip(t, a, c)
        dt = max(0.0, t - c)
        v = self.v(u)
        p = self.start + self.p(u) + v * dt + 0.5 * self.tail_a * dt**2
        s, ds, dds = evaluate(self.progress, u)
        h, dh, ddh = evaluate(self.tail, max(u, b))
        A = Rotation.from_rotvec(self.sweep * s).as_matrix()
        B = Rotation.from_rotvec(self.roll * (h + dt)).as_matrix()
        left = B.T @ self.sweep
        w = left * ds + self.roll * dh
        alpha = left * dds + self.roll * ddh - cross(self.roll * dh, left * ds)
        return Frame(p, v + self.tail_a * dt, self.a(u), A @ B, w, alpha)


def ballistic(h, path, t0, aim=True):
    """Integrate an approximate *free* approach backwards from the moving gate.

    The prediction uses the low reel bias, not the actual forward line state.
    No time reversal is performed on the measured MuJoCo flight.
    """
    cfg = h.cfg
    g = 0.326
    braking = cfg.free_tension / h.mass
    distance = cfg.end_range - g
    duration = 2 * distance / (cfg.arrival + np.sqrt(cfg.arrival**2 + 2 * braking * distance))
    stop = t0 + duration
    gate = path(stop)
    n = h.direction
    near = h.arm + g * n
    p, v, _ = gate.carry(near, -n * (cfg.arrival + braking * duration), -n * braking)
    R = gate.R @ h.mount
    w = h.mount.T @ gate.w

    def rhs(t, y):
        b = path(t)
        R = Rotation.from_quat(y[6:10]).as_matrix()
        r = R.T @ (b.p + b.R @ h.guide - y[:3]) - h.eye
        force = r * (cfg.free_tension / np.linalg.norm(r))
        q = y[6:9]
        w = y[10:13]
        qdot = 0.5 * np.r_[y[9] * w + cross(q, w), -q @ w]
        wd = np.linalg.solve(h.I, cross(h.eye, force) - cross(w, h.I @ w))
        return np.r_[y[3:6], R @ force / h.mass, qdot, wd]

    y = np.r_[p, v, Rotation.from_matrix(R).as_quat(), w]
    result = solve_ivp(rhs, (stop, t0), y, method="DOP853", rtol=1.0e-10, atol=1.0e-11)
    if not result.success:
        raise ValueError("Ballistic prediction failed")
    y = result.y[:, -1]
    b = path(t0)
    d = rhs(t0, y)
    r = b.R.T @ (y[:3] - b.p)
    dr = b.R.T @ (y[3:6] - b.v) - cross(b.w, r)
    ddr = b.R.T @ (d[3:6] - b.a) - 2 * cross(b.w, dr) - cross(b.alpha, r) - cross(b.w, cross(b.w, r))
    C = h.mount.T @ b.R.T @ Rotation.from_quat(y[6:10]).as_matrix()
    delta = Rotation.from_matrix(C).as_rotvec()
    relative = C.T @ h.mount.T @ b.w
    dw = y[10:13] - relative
    ddw = d[10:13] - C.T @ h.mount.T @ b.alpha + cross(dw, relative)
    if not aim:
        r = h.arm + cfg.end_range * n
        dr = -cfg.arrival * n
        ddr = -braking * n
        delta = dw = ddw = np.zeros(3)
    return stop, [r, dr, ddr], rotation_boundary(delta, dw, ddw)


class LegPath(Route):
    """Station targets in each socket's local basis, not mirror constraints."""

    def __init__(self, h, task, path, leg):
        cfg = h.cfg
        super().__init__(cfg, h.mass)
        self.path = path
        self.bridge = None
        self.arm = h.arm = h.initial - path.start
        self.mount = h.mount
        self.basis = np.column_stack((h.plane, h.mount @ h.jet.basis[0]))
        self.station = self.arm + self.basis @ np.array([leg.distance, leg.outboard, leg.lift])
        self.intercept, terminal, angular = ballistic(h, path, self.end, task.guide == "intercept")
        # Start with the same free ejection as the stationary experiment.
        zero = np.zeros(3)
        kinematics = [h.plane @ x for x in super().reference(self.start)]
        kinematics[0] += self.arm
        kinematics[2] = -cfg.free_tension / h.mass * h.direction
        station = [self.station, zero, zero]
        self.out = curves([self.start, self.hold], [kinematics, station])
        self.inbound = curves([self.retract, self.end], [station, terminal])
        self.correction = curves([self.retract, self.end], [[zero, zero, zero], angular])
        self.dark = terminal
        self.target = terminal[0] - self.arm

    def reference_frame(self, t, carrier):
        if self.bridge is not None and self.bridge.begin <= t < self.bridge.end:
            return self.bridge(t)
        if t < self.hold:
            r, dr, ddr = evaluate(self.out, t)
        elif t < self.retract:
            r, dr, ddr = self.station, np.zeros(3), np.zeros(3)
        else:
            r, dr, ddr = evaluate(self.inbound, t)
        R = self.mount
        w = R.T @ carrier.w
        alpha = R.T @ carrier.alpha
        if t >= self.retract:
            delta, v, a = evaluate(self.correction, t)
            v, a = body_rates(delta, v, a)
            Q = Rotation.from_rotvec(delta).as_matrix()
            R = R @ Q
            alpha = Q.T @ alpha - cross(v, Q.T @ w) + a
            w = Q.T @ w + v
        return Frame(*carrier.carry(r, dr, ddr), carrier.R @ R, w, alpha)


def taper(x):
    if x >= 1.0:
        return 1.0
    return x**3 * (10.0 + x * (6.0 * x - 15.0))


def direct(h, t, s, carrier, task):
    cfg = h.cfg
    guide = h.route
    th = t + PERIOD * 0.5
    u = h.jet
    T = cfg.free_tension
    a = 0.0
    if th < 0.7:
        T += 800.0 * (1.0 - smooth(th / 0.7))
    if not (guide.start <= th < guide.end) or h.caught:
        u.allocate(rest=th >= guide.end)
    else:
        target = guide.reference_frame(t, carrier)
        h.w = h.omega
        accel, alpha = target.command(h, 1.5)
        axial = h.R @ h.axis
        a = float(s.direction @ (accel - carrier.a))
        feed = smooth((th - guide.start) / 1.5) * taper((guide.end - th) / task.taper)
        T += (cfg.pull + max(0.0, -h.mass * float(axial @ accel))) * feed
        rope = h.R.T @ s.direction * s.T
        force = h.mass * (h.R.T @ accel) + rope
        moment = h.I @ alpha + cross(h.omega, h.I @ h.omega) + cross(h.eye, rope)
        u.allocate(force, moment, distance=s.axial)
    h.pull = 0.0 if h.caught else min(cfg.tension_limit, T)
    h.accel = a
    if h.caught and task.assist:
        # Support the attached load while accelerating. Only after the old
        # geometric and relative velocity tests pass. The bounded collar has
        # an equal and opposite reaction in all RK4 substages.
        force = h.mass * carrier.carry(h.arm, np.zeros(3), np.zeros(3))[2]
        spin = h.mount.T @ carrier.w
        moment = h.I @ (h.mount.T @ carrier.alpha) + cross(spin, h.I @ spin)
        h.assist = (force, h.R @ moment - cross(h.R @ h.seat, force))


class Moving(Coupled):
    def __init__(self, task=None, dt=0.01, cfg=None):
        if task is None:
            task = Sortie()
        if cfg is None:
            cfg = Experiment(pull=task.pull)
        if (
            cfg.sides != "lr"
            or cfg.drive == "deploy"
            or cfg.reel != "controlled"
            or cfg.pull != task.pull
        ):
            raise ValueError("Use two arms, stowed rear housings and matching controlled reels")
        super().__init__(cfg, dt)
        if task.final_a is None:
            # During unpowered closure, to first order v_in * omega x n
            # offsets half the transverse acceleration of the carrier.
            # One common acceleration balances the two unequal approaches.
            mean = np.mean([h.direction for h in self.hands], axis=0)
            R = Path(self.mother.home, replace(task, final_a=(0.0, 0.0, 0.0)))(task.knots[-1] + 16.0).R
            a = (
                (task.left.arrival + task.right.arrival)
                * R
                @ cross(D2R * np.asarray(task.final_rate), mean)
            )
            task = replace(task, final_a=tuple(a))
        self.task = task
        self.path = Path(self.mother.home, task)
        bases = [np.column_stack((h.plane, h.mount @ h.jet.basis[0])) for h in self.hands]
        requested = task.stations
        arms = [h.initial - self.mother.home for h in self.hands]
        if requested is None:
            requested = [
                arm + B @ np.array([leg.distance, leg.outboard, leg.lift])
                for arm, B, leg in zip(arms, bases, (task.left, task.right), strict=True)
            ]
        self.goals = np.array(requested)
        picks, self.plans = assignment(self.hands, requested, task.reassign)
        for i, h in enumerate(self.hands):
            leg = task.left if h.side == "l" else task.right
            if task.stations is not None:
                x, y, z = bases[i].T @ (picks[i] - arms[i])
                leg = replace(leg, distance=float(x), outboard=float(y), lift=float(z))
            h.cfg = replace(
                cfg,
                offset=leg.outboard,
                **{k: v for k, v in vars(leg).items() if k not in ("outboard", "lift")},
            )
            h.route = LegPath(h, task, self.path, leg)
            if task.knots[0] < h.route.start:
                raise ValueError("Start the carrier turn after clearing both hands")
        self.route = self.hands[0].route

    def control(self, t, sensors):
        stop = monitor(self.mother, self.hands, sensors)
        if stop is not None:
            self.bad_limit = stop
        b = self.path(t)
        for h, s in zip(self.hands, sensors, strict=True):
            direct(h, t, s, b, self.task)
        self.mother.control(*reaction(self.mother, self.hands, sensors), reference=b)
