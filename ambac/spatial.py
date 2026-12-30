"""Three-axis shape planning on SO(3), in normalized cycle time.

The first six coordinates of MuJoCo's mass matrix map velocities to momentum.
Eliminate translation and prescribe a body-frame *momentum* pulse if RCS is
enabled. Even for a hybrid maneuver the base attitude is not an actuator.
"""

from dataclasses import dataclass
from functools import lru_cache
from typing import ClassVar

import mujoco as mj
import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import root
from scipy.spatial.transform import Rotation as Rot

from .dynamics import G0, ISP, XML

PODS = ("wrist_l", "wrist_r", "ankle_l", "ankle_r")
NQ = 12
ZERO = (0.0, 0.0, 0.0)
IDENTITY = (1.0, 0.0, 0.0, 0.0)
# Control envelope inside the hard stops. Fold angles are positive on both sides.
LOW = np.deg2rad([-85, 0, 0] * 4)
HIGH = np.deg2rad([85, 78, 116] * 2 + [85, 60, 108] * 2)
# Two temporally overlapping poses, and a possible nonzero finishing pose.
_PULSE = BSpline(np.r_[np.zeros(5), np.linspace(0, 1, 6), np.ones(5)], [0, 0, 0, 1, 1, 0, 0, 0, 0, 0], 5)


def set_motor_limits(m, cap):
    """Accept one symmetric torque rating, or one per motor in MJCF order."""
    limits = np.asarray(cap, dtype=float)
    if limits.shape not in ((), (m.nu,)) or not np.all(np.isfinite(limits) & (limits > 0)):
        raise ValueError("Expected a positive finite rating for each motor")
    m.actuator_ctrlrange[:, 0] = -limits
    m.actuator_ctrlrange[:, 1] = limits


def model(dt=0.004, cap=100_000.0):
    if not 0 < dt or not np.isfinite(dt):
        raise ValueError("Time step must be positive and finite")
    m = mj.MjModel.from_xml_path(str(XML.with_name("articulated.xml")))
    m.opt.timestep = dt
    set_motor_limits(m, cap)
    assert m.nu == NQ and all(m.joint(i + 1).name == m.actuator(i).name for i in range(NQ))
    return m


def pod_names(m):
    """An MJCF may place RCS clusters separately from the default tool sites."""
    sites = tuple(m.site(i).name for i in range(m.nsite))
    custom = tuple(name for name in sites if name.startswith("rcs_"))
    # A shape-only calculation needs no pods. A surveyed vehicle without
    # dedicated RCS must not inherit hypothetical wrist/ankle clusters.
    return custom or (PODS if set(PODS).issubset(sites) else ())


def rotation(q):
    """Scalar-first quaternion, in the same order as MJCF."""
    return Rot.from_quat(q, scalar_first=True)


def quaternion(r):
    return tuple(r.as_quat(canonical=True, scalar_first=True).tolist())


def basis(s):
    """Two bounded C² pulses and a quintic step. Derivatives in unit time."""
    s = np.asarray(s)
    h = [s**3 * (10 + s * (-15 + 6 * s)), 30 * s**2 * (1 - s) ** 2, 60 * s * (1 - s) * (1 - 2 * s)]
    return np.stack(
        [np.stack([_PULSE(s, nu=i), (-1) ** i * _PULSE(1 - s, nu=i), h[i]], axis=-1) for i in range(3)]
    )


@lru_cache(maxsize=32)
def grid(n):
    return basis(np.linspace(0, 1, n + 1))


def path(keys, n):
    return grid(n) @ np.asarray(keys).reshape(3, NQ)


def profile(s, duty, midpoint=None):
    """Unit-area trapezoid f and f'. Use step midpoints at valve edges."""
    scale = 1 / (duty * (1 - duty))
    envelope = scale * np.minimum(np.minimum(s, 1 - s), duty)
    u = s if midpoint is None else midpoint
    slope = scale * ((u < duty).astype(float) - (u >= 1 - duty))
    return envelope, slope


def integrate(omega):
    """Fourth-order Lie group integration of R' = R [ω]×.

    Use Simpson's quadrature with the first noncommutative Magnus correction.
    Products are in chronological order. Input includes the midpoint of each
    interval and both endpoints. Leading batch dimensions are supported.
    """
    n = omega.shape[-2] - 1
    if n < 2 or n % 2:
        raise ValueError("Use an even number of subintervals")
    a, b, c = omega[..., :-1:2, :], omega[..., 1::2, :], omega[..., 2::2, :]
    h = 2.0 / n
    rv = (a + 4 * b + c) * (h / 6) + (h * h / 12) * np.cross(a, c)
    r = Rot.from_rotvec(rv.reshape(-1, 3)).as_matrix().reshape(*rv.shape[:-1], 3, 3)
    while r.shape[-3] > 1:
        k = r.shape[-3] // 2 * 2
        mul = r[..., :k:2, :, :] @ r[..., 1:k:2, :, :]
        r = np.concatenate([mul, r[..., k:, :, :]], axis=-3) if k < r.shape[-3] else mul
    return Rot.from_matrix(r[..., 0, :, :])


def cross_inertia(positions, torque):
    """Minimum sum of squared forces for zero net force and specified couple.

    Centering on the mean of the nozzles guarantees zero resultant. Works
    for any four noncollinear sites, regardless of the current center of mass.
    """
    r = positions - positions.mean(axis=-2, keepdims=True)
    rr = r.swapaxes(-1, -2) @ r
    gram = np.eye(3) * np.trace(rr, axis1=-2, axis2=-1)[..., None, None] - rr
    dual = np.linalg.solve(gram, np.asarray(torque)[..., None])[..., 0]
    return np.cross(dual[..., None, :], r)


class Connection:
    """Fast shape-to-momentum map. No engine time stepping in the planner."""

    def __init__(self, m=None):
        self.m = model() if m is None else m
        self.d = mj.MjData(self.m)
        self.mass = self.m.body_mass.sum()
        self.sites = np.array([self.m.site(tag).id for tag in pod_names(self.m)], dtype=int)
        self.bodies = self.m.site_bodyid[self.sites]
        self.initial = self.matrices(np.zeros((1, self.m.nu)))[0, :, :3]

    def matrices(self, q, positions=None):
        """Reduced inertia matrices [I(q) B(q)] about the moving system COM."""
        m, d = self.m, self.d
        shapes = q.reshape(-1, m.nu)
        matrices = np.empty((len(shapes), m.nv, m.nv))
        joints = d.qpos[7:]
        for i, values in enumerate(shapes):
            joints[:] = values
            mj.mj_fwdKinematics(m, d)
            mj.mj_crb(m, d)
            mj.mj_fullM(m, d, matrices[i])
            if positions is not None:
                positions[i] = d.site_xpos[self.sites]
        # M_tt = total_mass * 1. qpos[:7] = [0,0,0,1,0,0,0] throughout.
        bottom = matrices[:, 3:6, 3:] - (matrices[:, 3:6, :3] / self.mass) @ matrices[:, :3, 3:]
        return bottom.reshape(*q.shape[:-1], 3, m.nu + 3)

    def momentum(self, q, v, positions=None):
        mat = self.matrices(q, positions)
        I = mat[..., :3]
        link = (mat[..., 3:] @ v[..., None])[..., 0]
        return I, link

    def geometric(self, keys, n=40):
        q, v = path(keys, n)[:2]
        I, link = self.momentum(q, v)
        return integrate(np.linalg.solve(I, -link[..., None])[..., 0])


@dataclass(frozen=True)
class Maneuver:
    """A smooth shape trajectory and RCS command in normalized cycle time."""

    name: str
    duration: float
    keys: tuple[float, ...]
    moment: tuple[float, float, float]  # normalized body momentum H*T_cycle
    goal: tuple[float, ...]
    start: tuple[float, ...] = IDENTITY
    cycles: int = 1
    duty: float = 0.5
    spin: tuple[float, float, float] = ZERO  # initial body rate in deg/s
    motion: ClassVar[str] = "spatial"

    @property
    def mount(self):
        return "off" if not any(self.moment) and not any(self.spin) else "pods"

    @property
    def closed(self):
        return not any(self.keys[2 * NQ :])

    def __post_init__(self):
        if (
            len(self.spin) != 3
            or not np.isfinite(self.spin).all()
            or (any(self.spin) and self.cycles > 1)
        ):
            raise ValueError("Initial spin must be one finite body vector for a single maneuver")
        if (
            len(self.keys) != 3 * NQ
            or len(self.moment) != 3
            or not np.isfinite([*self.keys, *self.moment, self.duration]).all()
        ):
            raise ValueError("Invalid shape or momentum parameters")
        if (
            self.duration <= 0
            or not 0 < self.duty <= 0.5
            or self.cycles < 1
            or int(self.cycles) != self.cycles
        ):
            raise ValueError("Invalid timing")
        if self.cycles != 1 and not self.closed:
            raise ValueError("Repeat only closed shapes")
        for quat in [self.start, self.goal]:
            if len(quat) != 4 or not np.isclose(np.linalg.norm(quat), 1.0, rtol=1.0e-9):
                raise ValueError("Expected a unit quaternion")


class Arc:
    """One unit-duration movement. Solve a full 3-D shooting problem."""

    def __init__(self, connection, keys, n, duty=0.5, *, trajectory=None):
        self.connection = connection
        self.keys = np.asarray(keys).reshape(-1, connection.m.nu)
        self.n = n
        self.duty = duty
        self.q, self.v, self.a = path(keys, n) if trajectory is None else trajectory
        if (
            self.q.shape != (n + 1, connection.m.nu)
            or self.v.shape != self.q.shape
            or self.a.shape != self.q.shape
        ):
            raise ValueError("Invalid sampled joint trajectory")
        self.sites = np.empty((n + 1, len(connection.sites), 3))
        I, link = connection.momentum(self.q, self.v, self.sites)
        self.inertia = I
        self.inverse = np.linalg.inv(I)
        self.geometric = -(self.inverse @ link[..., None])[..., 0]
        self.f, self.df = profile(np.linspace(0.0, 1.0, n + 1), duty)
        self.h0 = None

    def incoming(self, normalized):
        """Add a brake ramp H0*T*(1-s) to the angular momentum history."""
        self.h0 = np.asarray(normalized)
        self.bias = (self.inverse @ self.h0) * np.linspace(1.0, 0.0, self.n + 1)[:, None]
        return self

    def omega(self, moment):
        base = self.geometric if self.h0 is None else self.geometric + self.bias
        return base + (self.inverse @ moment) * self.f[:, None]

    def correction(self, target, guess=None):
        """Find the vector pulse needed for the remaining SO(3) error."""
        if guess is None:
            zero_rate = self.geometric if self.h0 is None else self.geometric + self.bias
            guess = (integrate(zero_rate).inv() * target).as_rotvec()
        else:
            guess = np.linalg.solve(self.connection.initial, guess)

        def error(x):
            return (target.inv() * integrate(self.omega(self.connection.initial @ x))).as_rotvec()

        sol = root(error, guess, tol=1.0e-10)
        if np.linalg.norm(sol.fun) > 1.0e-8:
            raise ValueError("RCS shooting residual too large")
        return self.connection.initial @ sol.x

    def torque(self, moment):
        # dH_world / ds = R (H_body' + ω_body × H_body).
        if self.h0 is not None:
            h = self.f[:, None] * moment + np.linspace(1.0, 0.0, self.n + 1)[:, None] * self.h0
            return self.df[:, None] * moment - self.h0 + np.cross(self.omega(moment), h)
        return self.df[:, None] * moment + self.f[:, None] * np.cross(self.omega(moment), moment)

    def forces(self, moment):
        return cross_inertia(self.sites, self.torque(moment))

    def effort(self, moment, *, edges=False, fixed_axes=False):
        """Required normalized motor torques under these point forces."""
        c = self.connection
        m, d = c.m, c.d
        omega = self.omega(moment)
        firing = bool(np.any(moment)) or self.h0 is not None
        ix = np.arange(self.n + 1)
        if firing and edges:
            # Include BOTH limits of each discontinuous switch for maxima
            # and quadrature. Grid size is aligned to all allowed duty factors.
            ix = np.sort(
                np.r_[
                    ix, np.unique(np.rint(self.n * np.array([self.duty, 1.0 - self.duty])).astype(int))
                ]
            )
            s = ix / self.n
            mid = np.r_[0.5 * (s[1:] + s[:-1]), 1.0]
            same = np.flatnonzero(np.diff(ix) == 0)
            mid[same] = mid[same - 1]
            f, df = profile(s, self.duty, mid)
            torque = df[:, None] * moment + f[:, None] * np.cross(omega[ix], moment)
            if self.h0 is not None:
                torque += np.cross(omega[ix], (1.0 - s[:, None]) * self.h0) - self.h0
            forces = cross_inertia(self.sites[ix], torque)
        else:
            forces = self.forces(moment) if firing else np.zeros_like(self.sites)
        tau = np.empty((len(ix), m.nu))
        thrust = np.linalg.norm(forces, axis=-1)
        mass = np.empty((m.nv, m.nv))
        zero = np.zeros(3)
        from .dynamics import motor_effort

        for j, i in enumerate(ix):
            d.qpos[7:] = self.q[i]
            d.qvel[3:6] = omega[i]
            d.qvel[6:] = self.v[i]
            mj.mj_fwdPosition(m, d)
            mj.mj_fwdVelocity(m, d)
            d.qfrc_applied.fill(0.0)
            if firing:
                if fixed_axes:
                    # Each signed component comes from a different valve.
                    # Charge total flow in the current forearm/shin axes.
                    axes = d.site_xmat[c.sites].reshape(-1, 3, 3)
                    components = np.einsum("nij,ni->nj", axes, forces[j])
                    thrust[j] = np.abs(components).sum(axis=1)
                for b, r, f in zip(c.bodies, self.sites[i], forces[j], strict=True):
                    mj.mj_applyFT(m, d, f, zero, r, b, d.qfrc_applied)
            tau[j] = motor_effort(m, d, self.a[i], mass)
        return tau, thrust, ix

    def measures(self, moment, *, fixed_axes=False, ratings=None):
        tau, thrust, ix = self.effort(moment, edges=True, fixed_axes=fixed_axes)
        power = np.maximum(tau * self.v[ix], 0).sum(axis=-1)
        result = dict(
            torque=np.abs(tau).max(),
            rate=np.abs(self.v).max(),
            force=thrust.max(),
            fuel=np.trapezoid(thrust.sum(axis=-1), ix / self.n) / (ISP * G0),
            work=np.trapezoid(power, ix / self.n),
            peak_power=power.max(),
        )
        if ratings is not None:
            result["utilization"] = np.max(np.abs(tau) / ratings)
        return result
