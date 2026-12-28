"""Free-base 18 m robot on a horizontal plane, dual support and short flights.

Only hinge motors act. The ground is an ordinary unilateral MuJoCo contact.
The zero-angular-momentum leg linkage produces a vertical approach with
level soles, without any externally imposed base displacement.
"""

from dataclasses import dataclass
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import CubicSpline
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation

from . import OUT
from .common import D2R
from .path import ready

FOLDER = OUT / "operations" / "surface"
MOON = 1.624
SOLE = np.array([0.40, 0.0, -1.60])
FOOT = np.array([1.61, 0.91])


def xml(g=MOON, mu=0.7, dt=0.001, *, source=None, contact_rate=1.0):
    if not (g > 0.0 and mu > 0.0 and dt > 0.0):
        raise ValueError("Invalid surface parameters")
    if isinstance(source, str) and source.lstrip().startswith("<mujoco"):
        robot = ET.fromstring(source)
    else:
        robot = ET.parse(source or OUT / "rx78" / "rx78.xml").getroot()
    robot.set("model", "surface_test")
    opt = robot.find("option")
    opt.set("gravity", f"0 0 {-g:.12g}")
    opt.set("timestep", str(dt))
    opt.set("integrator", "implicitfast")
    opt.set("cone", "elliptic")
    opt.set("impratio", "20")
    opt.set("solver", "Newton")
    opt.set("iterations", "80")
    opt.set("tolerance", "1e-11")
    opt.find("flag").set("contact", "enable")
    if not np.isfinite(contact_rate) or contact_rate <= 0 or 0.012 / contact_rate < 2 * dt:
        raise ValueError("Resolve the contact time constant with at least two steps")
    contact = dict(
        friction=f"{mu} .005 .0001",
        condim="3",
        solref=(".012 1" if contact_rate == 1 else f"{0.012 / contact_rate:.14g} 1"),
        solimp=".95 .985 .002",
    )
    for b in robot.iter("geom"):
        b.attrib.update(contact, contype="2", conaffinity="1")
    world = robot.find("worldbody")
    ET.SubElement(
        world,
        "geom",
        type="plane",
        name="ground",
        pos="0 0 0",
        size="0 0 .1",
        contype="1",
        conaffinity="2",
        rgba=".42 .45 .48 1",
        **contact,
    )
    ET.indent(robot)
    return ET.tostring(robot, encoding="unicode") + "\n"


def sole_geometry(m):
    """Bottom faces of the calibrated contact boxes in the two foot frames."""
    local = []
    sizes = []
    for side in "lr":
        foot = m.body("foot_" + side)
        (ix,) = np.flatnonzero(m.geom_bodyid == foot.id)
        if m.geom_type[ix] != mj.mjtGeom.mjGEOM_BOX or not np.allclose(m.geom_quat[ix], [1, 0, 0, 0]):
            raise ValueError("The stance controller expects one aligned contact box per foot")
        half = m.geom_size[ix]
        sizes.append(half[:2])
        local.append(m.geom_pos[ix] - [0, 0, half[2]])
    np.testing.assert_allclose(sizes[0], sizes[1])
    np.testing.assert_allclose(local[0], local[1] * [1, -1, 1], atol=1.0e-6)
    d = mj.MjData(m)
    mj.mj_fwdPosition(m, d)
    centers = [d.xpos[m.body("foot_" + side).id] + v for side, v in zip("lr", local, strict=True)]
    spacing = (centers[0][1] - centers[1][1]) / 2.0
    return np.array(local), sizes[0].copy(), float(spacing)


def pads(d, feet, local):
    return d.xpos[feet] + (d.xmat[feet].reshape(-1, 3, 3) @ local[..., None])[..., 0]


class LegCurve:
    """Tabulate a one-dimensional family of double-support postures.

    Solve for torso tilt and hip pitch against knee angle such that the
    mass center remains directly above mid-foot and angular momentum
    about the COM vanishes. Ankle pitch enforces horizontal feet.
    """

    def __init__(self, m, *, measured=False, pressure_x=0.0):
        self.soles = np.tile(SOLE, (2, 1))
        self.pad = FOOT
        self.spacing = 1.24
        if measured:
            self.soles, self.pad, self.spacing = sole_geometry(m)
        # Plan a support point along the sole without moving the contact
        # geometry. Report the motion of the actual sole centres below.
        self.centres = self.soles.copy()
        if abs(pressure_x) >= self.pad[0]:
            raise ValueError("Support point outside the sole")
        self.soles[:, 0] += pressure_x
        self.pressure_x = pressure_x
        self.m = m
        self.d = mj.MjData(m)
        self.body = [m.body("foot_" + k).id for k in ("l", "r")]
        self.base = np.r_[0.0, ready()[:8], np.zeros(12)]
        S = self.S = np.zeros((21, 3))
        S[0, 0] = 1.0
        S[[9, 15], 1] = 1.0
        S[[12, 18], 2] = 1.0
        S[[14, 20]] = [-1.0, 1.0, -1.0]
        self.B = np.vstack([np.zeros((4, 3)), S[:1], np.zeros((1, 3)), S[1:]])
        self.jac = np.empty((2, 3, m.nv))
        self.mass = np.empty((m.nv, m.nv))
        k0 = 44.0 * D2R
        h = brentq(lambda v: self.at([0.0, v, k0])[0][0], -20.0 * D2R, 69.0 * D2R)

        def ode(k, y):
            c, X = self.at([*y, k])
            return np.linalg.solve(X[:, :2], -X[:, 2])

        samples = []
        for k in [20.0, 100.0]:
            data = solve_ivp(
                ode,
                [k0, k * D2R],
                [0.0, h],
                method="DOP853",
                rtol=2.0e-12,
                atol=1.0e-13,
                t_eval=np.linspace(k0, k * D2R, 221),
            )
            if not data.success:
                raise ArithmeticError(data.message)
            samples.append(np.column_stack([data.y.T, data.t]))
        x = np.vstack([samples[0][::-1], samples[1][1:]])[::-1]
        H = np.array([self.at(p)[0][2] for p in x])
        self.curve = CubicSpline(H, x)
        self.height = CubicSpline(x[::-1, 2] / D2R, H[::-1])
        self.interval = H[[0, -1]]

    def at(self, y, *, sagittal=False):
        m, d = self.m, self.d
        angles = self.base + self.S @ y
        d.qpos[3:7] = Rotation.from_rotvec([0.0, angles[0], 0.0]).as_quat(scalar_first=True)
        d.qpos[7:] = angles[1:]
        mj.mj_fwdPosition(m, d)
        foot = self.body[0]
        p = d.xpos[foot] + d.xmat[foot].reshape(3, 3) @ self.soles[0]
        A, J = self.jac
        mj.mj_jacSubtreeCom(m, d, A, 1)
        mj.mj_jac(m, d, J, None, p, foot)
        mj.mj_fullM(m, d, self.mass)
        L = self.mass[4] - (self.mass[4, :3] / m.body_mass.sum()) @ self.mass[:3]
        rows = (A - J)[[0, 2]] if sagittal else (A - J)[0]
        return d.subtree_com[1] - p, np.vstack([rows, L]) @ self.B

    def evaluate(self, h, v=0.0, a=0.0):
        x = np.asarray(h)
        if np.min(x) < self.interval[0] or np.max(x) > self.interval[1]:
            raise ValueError("Height outside linkage")
        dy = self.curve(x, 1)
        V = np.asarray(v)[..., None]
        A = np.asarray(a)[..., None]
        return (
            self.base + self.curve(x) @ self.S.T,
            (dy * V) @ self.S.T,
            (self.curve(x, 2) * V**2 + dy * A) @ self.S.T,
        )


@dataclass(frozen=True)
class Jump:
    g: float = MOON
    mu: float = 0.7
    start_knee: float = 44.0
    deep_knee: float = 88.0
    toe_knee: float = 70.0
    v: float = 2.12
    delay: float = 0.48
    dip: float = 2.68
    drive: float = 0.64
    extend: float = 0.36
    rest: float = 2.0
    yaw: float = 0.0
    amplitude: float = 1.0
    damping: float = 1.0
    delay_air: float = 0.18
    support_pos: float = 4.0
    support_vel: float = 4.0
    support_momentum: float = 5.0
    flight_step: bool = True

    @property
    def launch(self):
        return self.delay + self.dip + self.drive

    @property
    def airtime(self):
        return 2.0 * self.v / self.g

    @property
    def land(self):
        return self.launch + self.airtime

    @property
    def total(self):
        return self.land + self.drive + self.dip + self.rest


def linkage(c, spec, t):
    """Virtual COM height over the soles. Only during stance is it the
    desired position above the ground. The flight COM is purely ballistic."""
    from scipy.interpolate import BPoly

    t = np.atleast_1d(t)
    h0, h1, h2 = c.height([spec.start_knee, spec.deep_knee, spec.toe_knee])
    u = np.minimum(t - spec.delay, spec.land + spec.dip + spec.drive - t)
    a, b = spec.dip, spec.dip + spec.drive
    rise = spec.extend
    if 2 * rise >= spec.airtime:
        raise ValueError("Not enough flight time")
    h3 = h2 + 0.48 * spec.v * rise
    poly = BPoly.from_derivatives(
        [0.0, a, b, b + rise], [[h0, 0.0, 0.0], [h1, 0.0, 0.0], [h2, spec.v, -spec.g], [h3, 0.0, 0.0]]
    )
    x = np.clip(u, 0, b + rise)
    h, v, acc = (poly(x, i) for i in range(3))
    v = np.where(t > 0.5 * (spec.launch + spec.land), -v, v)
    return c.evaluate(h, v, acc), h, v, acc


def pose(d, m, theta, q, sole=SOLE):
    d.qpos[3:7] = Rotation.from_rotvec([0.0, theta, 0.0]).as_quat(scalar_first=True)
    d.qpos[7:] = q
    mj.mj_fwdPosition(m, d)
    d.qpos[:3] -= d.subtree_com[1]
    foot = m.body("foot_l").id
    d.qpos[2] += d.subtree_com[1, 2] - (d.xpos[foot] + d.xmat[foot].reshape(3, 3) @ sole)[2]


def stroke(s, order=0):
    f = 64.0 * s**3 * (1.0 - s) ** 3
    d = 192.0 * s**2 * (1.0 - s) ** 2 * (1.0 - 2.0 * s)
    r = 4.0 * (s - 0.5)
    if order == 0:
        return np.stack([f, r * f], axis=-1)
    if order == 1:
        return np.stack([d, r * d + 4.0 * f], axis=-1)
    dd = 384.0 * s * (1.0 - s) * (1.0 - 5.0 * s + 5.0 * s**2)
    return np.stack([dd, r * dd + 8.0 * d], axis=-1)


def loop(c, spec, n=160, *, yaw_bias=0.0):
    """Synthesize a closed additional stroke for the ballistic phase.

    A bilateral tuck changes the yaw inertia; the two half-strokes
    of a scissoring motion therefore need not cancel. Prescribe only
    the relative rotation, never the actual base trajectory.
    """
    if not spec.yaw and not yaw_bias:
        return np.zeros((2, 20))
    T = spec.airtime
    s = np.linspace(0.0, 1.0, n + 1)
    (x, dx, _), *_rest = linkage(c, spec, spec.launch + s * T)
    u = np.clip((s * T - spec.delay_air) / (T - 2.0 * spec.delay_air), 0.0, 1.0)
    f, df = stroke(u), stroke(u, 1) * T / (T - 2.0 * spec.delay_air)
    return fit_loop(c.m, x, dx * T, f, df, spec.amplitude, spec.yaw + yaw_bias)


def fit_loop(m, x, dx_ds, f, df, amplitude, yaw_deg):
    """Solve a closed shape change over a normalized time grid."""
    from scipy.optimize import root

    from ..spatial import Connection, integrate
    from .slew import omega

    conn = Connection(m)
    shape = (
        np.array([12.0, 18.0, 0.0, 16.0] * 2 + [14.0, 20.0, 0.0, 22.0, -12.0, -5.0] * 2)
        * D2R
        * amplitude
    )
    q = x[:, 1:] + f[:, :1] * shape
    dq = dx_ds[:, 1:] + df[:, :1] * shape
    rel = Rotation.from_rotvec([0.0, x[0, 0], 0.0])

    def net(v):
        w = omega(conn, q + f[:, 1:] * v, dq + df[:, 1:] * v)
        return rel * integrate(w) * rel.inv()

    C = np.array([net(e).as_rotvec() for e in 1.0e-4 * np.eye(20)]).T * 1.0e4
    weights = np.array([1.0, 0.5, 0.75, 0.7] * 2 + [1.0, 0.3, 0.7, 0.25, 0.15, 0.45] * 2)
    K = weights[:, None] * np.linalg.pinv(C * weights)
    target = Rotation.from_rotvec([0.0, 0.0, yaw_deg * D2R])

    def residual(y):
        return (target.inv() * net(K @ y)).as_rotvec()

    res = root(residual, target.as_rotvec())
    if np.linalg.norm(res.fun) > 1.0e-7:
        raise ArithmeticError("No flight loop")
    return np.array([shape, K @ res.x])


@dataclass(frozen=True)
class Transfer:
    """Both feet remain planted. Load changes side twice with no thrusters."""

    g: float = MOON
    mu: float = 0.7
    start_knee: float = 44.0
    tilt: float = 2.0
    delay: float = 0.48
    swing: float = 3.8
    rest: float = 2.0
    damping: float = 1.0

    @property
    def total(self):
        return self.delay + 4 * self.swing + self.rest


def shift_curve(c, spec):
    """Close the leg chains with both soles fixed in world coordinates.
    The lateral hip rotation is the only free parameter. Adjust the pitch
    to maintain sagittal balance, and solve the three sole-axis equations.
    """
    from scipy.optimize import root

    m, d = c.m, c.d
    q0 = c.evaluate(c.height(spec.start_knee))[0][1:]
    mid = c.body
    ramp = np.linspace(-spec.tilt, spec.tilt, 51) * D2R

    def fk(b, x):
        h, t, r, a = x
        d.qpos[7:] = q0
        d.qpos[7 + 8 :] = [h, b, t, q0[11], r, a, h, -b, -t, q0[11], -r, a]
        mj.mj_fwdPosition(m, d)
        f = pads(d, mid, c.soles)
        err = Rotation.from_matrix(d.xmat[mid[0]].reshape(3, 3)).as_rotvec()
        return np.r_[err, d.subtree_com[1, 0] - f[:, 0].mean()], f.mean(0)

    results = []
    d.qpos[:7] = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
    for b in ramp:
        sol = root(lambda x, b=b: fk(b, x)[0], q0[[8, 10, 12, 13]])
        if np.linalg.norm(sol.fun) > 1.0e-9:
            raise ArithmeticError("Support closure failed")
        _, feet = fk(b, sol.x)
        results.append(np.r_[-feet, d.qpos[7:]])
    return CubicSpline(ramp, results)


def transfer(c, spec, t):
    """Inverse dynamics on a double-support reference. Resolve the nominal
    ground wrench into two foot loads and the corresponding motor effort.
    Only the motor command is passed to the forward simulation.
    """
    from .slew import step

    m = c.m
    d = mj.MjData(m)
    curve = shift_curve(c, spec)
    frac = np.clip((t - spec.delay) / spec.swing, 0.0, 4.0)
    j = np.minimum(frac.astype(int), 3)
    levels = np.array([0.0, -1.0, 0.0, 1.0, 0.0]) * D2R * spec.tilt
    s, v, a = step(frac - j) * np.diff(levels)[j]
    s += levels[j]
    x = curve(s)
    v = v[:, None] / spec.swing
    dx = curve(s, 1) * v
    ddx = curve(s, 2) * v * v + curve(s, 1) * (a[:, None] / spec.swing**2)
    foot = np.array(c.body)
    tau_ref = np.zeros(m.nv)
    M = np.empty((m.nv, m.nv))
    acc = np.zeros(m.nv)
    points = np.array([[0.0, c.spacing, 0.0], [0.0, -c.spacing, 0.0]])
    zero = np.zeros(3)
    out = np.zeros((len(t), m.nu + 3))
    # Smooth feedforward is tabulated at 100 Hz, PD feedback at simulator rate.
    grid = np.unique(np.r_[np.arange(0, len(t), max(1, round(0.01 / t[1]))), len(t) - 1])
    for i in grid:
        d.qpos[:3], d.qpos[7:] = x[i, :3], x[i, 3:]
        d.qvel[:3], d.qvel[6:] = dx[i, :3], dx[i, 3:]
        acc[:3], acc[6:] = ddx[i, :3], ddx[i, 3:]
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_fullM(m, d, M)
        rhs = d.qfrc_bias + M @ acc
        # Wrench in world frame about the midpoint on the floor.
        F = rhs[:3]
        W = rhs[3:6] + np.cross(x[i, :3], F)
        cop = np.array([-W[1], W[0]]) / F[2]
        left = 0.5 * (1.0 + cop[1] / c.spacing)
        if not 0.0 < left < 1.0 or abs(cop[0] + c.pressure_x) > c.pad[0]:
            raise ValueError(f"Two-foot split infeasible at {t[i]} s, left {left:.3f}")
        points[:, 0] = cop[0]
        loads = np.outer([left, 1.0 - left], F)
        loads[:, 0] += (
            np.array([-1.0, 1.0]) * (W[2] - np.cross(points, loads)[:, 2].sum()) / (2.0 * c.spacing)
        )
        if np.any(np.linalg.norm(loads[:, :2], axis=1) > spec.mu * loads[:, 2]):
            raise ValueError("Slip required by feedforward")
        tau_ref.fill(0.0)
        for b, force, p in zip(foot, loads, points, strict=True):
            mj.mj_applyFT(m, d, force, zero, p, b, tau_ref)
        assert np.linalg.norm((tau_ref - rhs)[:6]) < 1.0e-6
        out[i] = np.r_[rhs[6:] - tau_ref[6:], loads[:, 2], d.subtree_com[1, 2]]
    val = CubicSpline(t[grid], out[grid])(t)
    return x[:, 3:], dx[:, 3:], val[:, :20], val[:, 20:22], val[:, 22]


def run(
    spec=Jump(),
    dt=0.001,
    *,
    source=None,
    pressure_x=0.0,
    yaw_bias=0.0,
    motor_scale=1.0,
    servo_rate=1.0,
    contact_rate=1.0,
    guidance=None,
):
    from ..dynamics import motor_effort
    from .mechanical import limits

    R = spec
    if isinstance(R, Jump) and (R.airtime <= 2.0 * R.delay_air or R.delay_air < 0):
        raise ValueError("Invalid stroke delay")
    scale = np.asarray(motor_scale)
    if (
        scale.shape not in ((), (20,))
        or not np.all(np.isfinite(scale) & (scale > 0))
        or not (np.isfinite(servo_rate) and servo_rate > 0)
    ):
        raise ValueError("Invalid motor or servo scale")
    m = mj.MjModel.from_xml_string(xml(R.g, R.mu, dt, source=source, contact_rate=contact_rate))
    d = mj.MjData(m)
    curve = LegCurve(m, measured=source is not None, pressure_x=pressure_x)
    t = np.arange(round(R.total / dt) + 1) * dt
    n = len(t)
    mass = m.body_mass.sum()
    if isinstance(R, Transfer):
        if guidance is not None:
            raise ValueError("Jump guidance cannot drive a support transfer")
        q, dq, support, loads, h = transfer(curve, R, t)
        air = np.zeros(n, bool)
        coeff = np.zeros((2, 20))
        pose(d, m, 0.0, q[0], curve.soles[0])
    else:
        generator = linkage if guidance is None else guidance.motion
        (x, dx, ddx), h, _, ddh = generator(curve, R, t)
        air = (t >= R.launch) & (t < R.land)
        q = x[:, 1:]
        dq = dx[:, 1:]
        ddq = ddx[:, 1:]
        coeff = loop(curve, R, yaw_bias=yaw_bias)
        pulse_sec = R.airtime - 2.0 * R.delay_air
        if pulse_sec <= 0.0:
            raise ValueError("Flight too short for the chosen stroke")
        phase = np.clip((t - R.launch - R.delay_air) / pulse_sec, 0.0, 1.0)
        for j, data in enumerate([q, dq, ddq]):
            data += stroke(phase, j) @ coeff / pulse_sec**j
        pose(d, m, x[0, 0], q[0], curve.soles[0])
        if guidance is not None and hasattr(guidance, "initial_velocity"):
            # At the start of a running plant the feet are stationary and the
            # torso is already moving. Match the nominal *velocity* once.
            guidance.initial_velocity(m, d, curve, dx[0])
        loads = np.broadcast_to(0.5 * np.where(air, 0.0, mass * (R.g + ddh))[:, None], (n, 2)).copy()
        if loads.min() < -1.0e-6:
            raise ValueError("The stance would require downward contact force")
    foot = np.array([m.body("foot_" + k).id for k in ("l", "r")])
    plane = m.geom("ground").id
    tau_ref = np.zeros(m.nv)
    M = np.empty((m.nv, m.nv))
    _, cap, _ = limits()
    cap = cap * motor_scale
    m.actuator_ctrlrange[:] *= scale[..., None]
    if source is not None:
        cap = m.actuator_ctrlrange[:, 1].copy()
    kp = np.array([2.0, 2.0, 1.5, 1.8] * 2 + [6.0, 7.0, 3.0, 6.0, 5.0, 6.0] * 2) * 1.0e6
    kd = (
        np.array([0.2, 0.2, 0.06, 0.08] * 2 + [0.8, 0.8, 0.22, 0.52, 0.13, 0.24] * 2) * 1.0e6 * R.damping
    )
    kp *= servo_rate**2
    kd *= servo_rate
    zero = np.zeros(3)
    f = np.zeros(3)
    alpha = np.zeros(3)
    z = {
        key: np.zeros((n, k))
        for key, k in dict(
            qpos=m.nq,
            qvel=m.nv,
            com=3,
            velocity=3,
            H=3,
            force_l=3,
            force_r=3,
            moment=3,
            cop=3,
            contact=2,
            tau=m.nu,
            feet=6,
            lowest=2,
            soles=18,
        ).items()
    }
    z.update(t=t, h=h, q_cmd=q, dq_cmd=dq, normal_cmd=loads.sum(1), loads=loads)
    z["foot_cop"] = np.zeros((n, 2, 3))
    z["coeff"] = coeff
    z["energy"] = np.zeros(n)
    temp = np.zeros(6)
    peak = np.zeros(20)
    if guidance is not None:
        guidance.setup(z, curve, R)
    for i, clock in enumerate(t):
        mj.mj_step1(m, d)
        mj.mj_subtreeVel(m, d)
        if guidance is not None:
            guidance.apply(z, m, d, i)
        if isinstance(R, Transfer):
            mj.mj_fullM(m, d, M)
            u = support[i] + kp * (q[i] - d.qpos[7:]) + kd * (dq[i] - d.qvel[6:])
        elif air[i]:
            acc = (
                ddq[i]
                + 40.0 * servo_rate * (dq[i] - d.qvel[6:])
                + 400.0 * servo_rate**2 * (q[i] - d.qpos[7:])
            )
            u = motor_effort(m, d, acc, M)
        else:
            mj.mj_fullM(m, d, M)
            alpha[1] = ddx[i, 0]
            rhs = d.qfrc_bias + M[:, 3:6] @ alpha + M[:, 6:] @ ddq[i]
            f[2] = 0.5 * z["normal_cmd"][i]
            if guidance is not None:
                f[:2] = [0.5 * mass * guidance.horizontal[i, 2], 0.0]
            if guidance is not None and "support_jet" in z and z["support_jet"][i]:
                # Only the residual wrench must come from the floor. A jet
                # acts at its own moving site, not at the support centre.
                rhs -= d.qfrc_applied
                f -= 0.5 * z["thrust"][i]
            rhs += M[:, :3] @ ((2.0 * f - rhs[:3]) / mass)
            tau_ref.fill(0.0)
            center = pads(d, foot, curve.soles).mean(axis=0)
            shift = (
                R.support_pos * (d.subtree_com[1, :2] - center[:2])
                + R.support_vel * d.subtree_linvel[1, :2]
            )
            if guidance is not None:
                sx, sv, _ = guidance.horizontal[i]
                shift[0] -= R.support_pos * sx + R.support_vel * sv
            shift += (
                R.support_momentum
                * np.array([d.subtree_angmom[1, 1], -d.subtree_angmom[1, 0]])
                / (mass * R.g)
            )
            shift *= min(1.0, 0.9 / max(1.0e-9, np.linalg.norm(shift)))
            if guidance is not None:
                shift[0] += guidance.pressure[i]
                if "support_jet" in z and z["support_jet"][i]:
                    shift += guidance.residual_pressure(z, i, mass)
            for b, p in zip(foot, pads(d, foot, curve.soles), strict=True):
                p[:2] += shift
                mj.mj_applyFT(m, d, f, zero, p, b, tau_ref)
            u = rhs[6:] - tau_ref[6:] + kp * (q[i] - d.qpos[7:]) + kd * (dq[i] - d.qvel[6:])
        peak = np.maximum(peak, abs(u) / cap)
        d.ctrl[:] = np.clip(u, -cap, cap)
        z["qpos"][i] = d.qpos
        z["qvel"][i] = d.qvel
        z["com"][i] = com = d.subtree_com[1].copy()
        z["velocity"][i] = d.subtree_linvel[1]
        z["H"][i] = d.subtree_angmom[1]
        z["energy"][i] = 0.5 * d.qvel @ M @ d.qvel + mass * R.g * com[2]
        z["tau"][i] = d.ctrl
        z["feet"][i] = pads(d, foot, curve.centres).ravel()
        z["soles"][i] = d.xmat[foot].ravel()
        z["lowest"][i] = z["feet"][i, [2, 5]] - np.abs(d.xmat[foot, 6:8]) @ curve.pad
        if air[i] and R.flight_step and not d.ncon and z["lowest"][i].min() > 0.002:
            m.opt.integrator = mj.mjtIntegrator.mjINT_RK4
            mj.mj_step(m, d)
            m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
            if d.ncon:
                raise ArithmeticError("Contact in ballistic substep")
            continue
        mj.mj_step2(m, d)
        for j in range(d.ncon):
            c = d.contact[j]
            if plane not in c.geom:
                raise AssertionError("Unexpected internal contact")
            left = c.geom[0] == plane
            ident = m.geom_bodyid[c.geom[int(left)]]
            if ident not in foot:
                raise ArithmeticError(f"Non-foot contact at {clock:g} s")
            k = int(ident == foot[1])
            mj.mj_contactForce(m, d, j, temp)
            F = (1 if left else -1) * (temp[:3] @ c.frame.reshape(3, 3))
            z["force_r" if k else "force_l"][i] += F
            z["contact"][i, k] += int(F[2] > 1.0)
            z["cop"][i] += c.pos * F[2]
            z["foot_cop"][i, k] += c.pos * F[2]
            z["moment"][i] += np.cross(c.pos - com, F)
        for k, side in enumerate(("force_l", "force_r")):
            z["foot_cop"][i, k] /= max(1.0e-9, z[side][i, 2])
        z["cop"][i] /= max(1.0e-9, z["force_r"][i, 2] + z["force_l"][i, 2])
    if d.warning.number.any():
        raise ArithmeticError("MuJoCo warning")
    return z, peak
