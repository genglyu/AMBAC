"""Alternating footsteps for the two registered bipeds.

The inverse pendulum supplies a preview, not a constraint on the simulated
mass centre. Full spatial inverse dynamics updates the pressure target, then
forward simulation drives only the hinges. The base and the shoes stay free.
"""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.linalg import solve_banded
from scipy.spatial.transform import Rotation as Rot

from .common import D2R, G0
from .condition import assemble
from .flight import norm
from .ms_gravity import model
from .path import ready
from .surface import pads, sole_geometry, xml


@dataclass(frozen=True)
class Hardware:
    torque: float = 1.0
    speed: float = 1.0


@dataclass(frozen=True)
class Gait:
    g: float = G0
    mu: float = 0.7
    steps: int = 4
    stride: float = 1.3
    yaw: float = 0.0
    swing: float = 1.7
    transfer: float = 1.0
    gap: float = 0.40
    lift: float = 0.37
    width: float = 0.15
    push_x: float = 0.57
    push_y: float = 0.27
    depth: float = 0.43
    arm: float = 0.07
    padding: float = 5.5
    lean: float = 0.0
    sway: float = 0.0

    @property
    def cycle(self):
        return self.transfer + self.swing

    @property
    def active(self):
        return self.steps * self.cycle + self.transfer

    @property
    def total(self):
        return self.padding * 2 + self.active


def yawrot(x, p):
    a, b = np.cos(x), np.sin(x)
    return np.stack((a * p[..., 0] - b * p[..., 1], b * p[..., 0] + a * p[..., 1]), axis=-1)


def smooth(x):
    x = np.clip(x, 0.0, 1.0)
    return x**3 * (10.0 - 15.0 * x + 6.0 * x * x)


def leg_dims(m):
    return (
        m.body("hip_pitch_l_bearing").pos[1],
        -m.body("shin_l").pos[2],
        -m.body("ankle_roll_l_bearing").pos[2],
    )


def footprints(m, s, t):
    # Alternate stance/swing feet. The final step closes rather than
    # advancing past the last footprint. Foot yaw is changed only in swing.
    hip, L1, L2 = leg_dims(m)
    soles = sole_geometry(m)[0]
    width = hip + s.gap
    ankle = np.zeros((len(t), 2, 4))
    sides = [1.0, -1.0]
    ankle[:, :, 1] = np.array(sides) * width
    ankle[:, :, 2] = -soles[:, 2]
    centre = np.zeros(2)
    share = 0.5 * np.ones(len(t))
    yaw = 0.0
    times = []
    for i in range(s.steps):
        a = i % 2
        left = 0.0 if a == 0 else 1.0
        start = s.padding + i * s.cycle
        share += (left - (0.5 if i == 0 else 1.0 - left)) * smooth((t - start) / s.transfer)
        t0 = start + s.transfer
        f = np.clip((t - t0) / s.swing, 0.0, 1.0)
        d = smooth(f)
        arc = 64 * f**3 * (1.0 - f) ** 3
        if i + 1 < s.steps:
            angle = s.yaw * D2R / (s.steps - 1)
            centre = centre + yawrot(yaw + angle / 2, np.array([s.stride, 0.0]))
            yaw += angle
        xy = centre + yawrot(yaw, np.array([0.0, sides[a] * width]))
        initial = ankle[-1, a].copy()
        ankle[:, a, :2] += d[:, None] * (xy - initial[:2])
        ankle[:, a, 2] += arc * s.lift
        ankle[:, a, 3] += d * (yaw - initial[3])
        ankle[:, a, :2] += yawrot(ankle[:, a, 3], np.array([0.0, sides[a] * s.width])) * arc[:, None]
        times.append((a, t0, t0 + s.swing, xy[0], xy[1], yaw))
    share += (0.5 - share[-1]) * smooth((t - s.padding - s.cycle * s.steps) / s.transfer)
    w = np.column_stack((share, 1.0 - share))
    foot_cp = ankle[:, :, :2] + yawrot(
        ankle[:, :, 3], np.array([[s.push_x, -s.push_y], [s.push_x, s.push_y]])
    )
    cop = np.einsum("ij,ijk->ik", w, foot_cp)
    return ankle, w, foot_cp, cop, np.array(times)


def ik(m, s, ankle, root, yaw, shift):
    """Solve the actual hip Y-X-Z / knee Y / ankle X-Y chain, both sides."""
    h, L1, L2 = leg_dims(m)
    n = len(root)
    L1 = np.array([-m.body("shin_" + k).pos[2] for k in "lr"])
    L2 = np.array([-m.body("ankle_roll_" + k + "_bearing").pos[2] for k in "lr"])
    sign = np.array([1.0, -1.0])
    roll_base = -s.lean * shift
    pitch = ankle[:, :, 3]
    delta = root[:, None, :] - ankle[:, :, :3]
    delta[:, :, :2] += (
        yawrot(yaw[:, None], np.array([[0.0, h], [0.0, -h]])) * np.cos(roll_base)[:, None, None]
    )
    delta[:, :, 2] += np.sin(roll_base)[:, None] * h * sign
    dx, dy = np.moveaxis(yawrot(-pitch, delta[:, :, :2]), -1, 0)
    dz = delta[:, :, 2]
    ck = (dx * dx + dy * dy + dz * dz - L1**2 - L2**2) / (2 * L1 * L2)
    if abs(ck).max() > 1.0:
        raise ValueError(f"No reach, knee cosine {ck.max():.4f}")
    knee = np.arccos(ck)
    roll = np.arcsin(dy / (L2 + L1 * ck))
    tip = np.arctan2(-L1 * np.sin(knee), (L2 + L1 * ck) * np.cos(roll)) - np.arctan2(dx, dz)

    def turn(dim, q):
        return Rot.from_euler(dim, q.reshape(-1, 1))

    thigh = (
        turn("x", np.repeat(-roll_base, 2))
        * turn("z", pitch - yaw[:, None])
        * turn("y", -tip)
        * turn("x", -roll)
        * turn("y", -knee)
    )
    v = thigh.as_euler("YXZ").reshape(n, 2, 3)
    out = np.broadcast_to(ready(), (n, 20)).copy()
    out[:, 8:] = np.stack(
        (-v[:, :, 0], v[:, :, 1] * sign, v[:, :, 2] * sign, knee, roll * sign, tip), axis=-1
    ).reshape(n, 12)
    swing = yawrot(-yaw, ankle[:, 0, :2] - ankle[:, 1, :2])[:, 0] * s.arm
    out[:, 0] -= swing
    out[:, 4] += swing
    out[:, 1] += s.sway * shift
    out[:, 5] -= s.sway * shift
    return np.column_stack(
        (root, Rot.from_euler("ZX", np.column_stack((yaw, roll_base))).as_quat(scalar_first=True), out)
    )


def preview(y, h, g, dt):
    """Bounded solution of p = x - (h/g) d²x/dt² with rest boundaries."""
    r = h / (g * dt * dt)
    bands = np.broadcast_to(np.array([-r, 1.0 + 2 * r, -r])[:, None], (3, len(y))).copy()
    bands[0, 1] *= 2
    bands[2, -2] *= 2
    y = (
        np.pad(y, ((1, 1), (0, 0)), mode="reflect")[:-2]
        + 4 * y
        + np.pad(y, ((1, 1), (0, 0)), mode="reflect")[2:]
    ) / 6
    return solve_banded((1, 1), bands, y)


def inverse(m, t, q, yaw):
    d = mj.MjData(m)
    M = np.empty((m.nv, m.nv))
    # Convert the reference's roll and yaw rates into body rates. The base
    # is an unactuated free joint in the plant.
    R = Rot.from_quat(q[:, 3:7], scalar_first=True)
    lean = R.as_euler("ZYX")[:, 2]
    chart = CubicSpline(
        t, np.column_stack((q[:, :3], lean, np.zeros(len(t)), yaw, q[:, 7:])), bc_type="clamped"
    )
    dq = chart(t, 1)
    ddq = chart(t, 2)
    u, v = np.sin(lean), np.cos(lean)
    ddq[:, 4] = u * ddq[:, 5] + v * dq[:, 3] * dq[:, 5]
    ddq[:, 5] = v * ddq[:, 5] - u * dq[:, 3] * dq[:, 5]
    dq[:, 4] = u * dq[:, 5]
    dq[:, 5] *= v
    rhs = np.empty((len(t), m.nv))
    com = np.empty((len(t), 3))
    for i in range(len(t)):
        d.qpos[:] = q[i]
        d.qvel[:] = dq[i]
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_fullM(m, d, M)
        rhs[i] = d.qfrc_bias + M @ ddq[i]
        com[i] = d.subtree_com[1]
    F = rhs[:, :3]
    W = R.apply(rhs[:, 3:6]) + np.cross(q[:, :3], F)
    cop = np.column_stack((-W[:, 1], W[:, 0])) / F[:, 2, None]
    return cop, dq, rhs, W[:, 2], com


def reference(m, s, *, grid=0.025, iterations=11):
    if s.steps < 2 or not 0 < s.g or s.swing <= 0 or s.transfer <= 0:
        raise ValueError("Need alternating steps under gravity")
    n = round(s.total / grid)
    t = np.linspace(0, s.total, n + 1)
    h, L1, L2 = leg_dims(m)
    ankle, w, p, cop, steps = footprints(m, s, t)
    yaw = ankle[:, :, 3].mean(1)
    from scipy.ndimage import gaussian_filter1d

    shift = gaussian_filter1d(w[:, 0] - w[:, 1], s.cycle * 0.195 / t[1])
    height = L1 + L2 - s.depth + ankle[0, 0, 2]
    root = np.column_stack((preview(cop, height, s.g, t[1]), np.full(len(t), height)))
    for j in range(iterations):
        q = ik(m, s, ankle, root, yaw, shift)
        cp, dq, rhs, Wz, com = inverse(m, t, q, yaw)
        if j < iterations - 1:
            root[:, :2] += preview(cop - cp, height, s.g, t[1]) * 1.13
    error = norm(cop - cp)
    if error.max() > 0.01:
        raise ArithmeticError(f"Required pressure error {error.max():.5f} m")
    p += (cp - cop)[:, None, :]
    loads = w[:, :, None] * rhs[:, None, :3]
    if rhs[:, 2].min() <= 0:
        raise ArithmeticError("Negative normal force")
    moment = Wz - (p[:, :, 0] * loads[:, :, 1] - p[:, :, 1] * loads[:, :, 0]).sum(1)
    # Spread the yaw moment over the two contact patches. The physical
    # contacts still have to realise these moments through friction.
    tau = np.empty((len(t), m.nu))
    feet = [m.body("foot_" + side).id for side in "lr"]
    d = mj.MjData(m)
    nominal = np.zeros(m.nv)
    expected = np.empty_like(ankle[:, :, :3])
    for i, row in enumerate(q):
        d.qpos[:] = row
        mj.mj_fwdPosition(m, d)
        expected[i] = d.xpos[feet]
        nominal.fill(0.0)
        for a, foot in enumerate(feet):
            mj.mj_applyFT(
                m,
                d,
                loads[i, a],
                np.array([0.0, 0.0, moment[i] * w[i, a]]),
                np.r_[p[i, a], 0.0],
                foot,
                nominal,
            )
        if abs(nominal[:6] - rhs[i, :6]).max() > 1.0e-6:
            raise ArithmeticError("Unbalanced reference")
        tau[i] = rhs[i, 6:] - nominal[6:]
    if abs(expected - ankle[:, :, :3]).max() > 2.0e-5:
        raise ArithmeticError(f"Invalid leg IK {abs(expected - ankle[:, :, :3]).max()}")
    return dict(
        t=t,
        q=q,
        dq=dq,
        com=com,
        tau=tau,
        ankle=ankle,
        loads=loads,
        cop=cp,
        steps=steps,
        residual=error,
        yaw_moment=moment,
    )


def plant(key, s, hw=Hardware(), dt=0.001):
    name, source = model(key)
    rig = assemble(name).vehicle("native")
    m = mj.MjModel.from_xml_string(xml(s.g, s.mu, dt, source=source))
    m.actuator_ctrlrange[:] *= hw.torque
    return m, rig.speed * hw.speed


def joint_servo(ref, t, servo, *, adjust=None, disturb=None):
    """Map an observed state to a command, also usable without a simulator."""
    # Convert smooth feedforward and joint references to the servo clock.
    q, dq, tau = [CubicSpline(ref["t"], ref[k])(t) for k in ("q", "dq", "tau")]
    a = np.array([2.0, 2.0, 0.9, 1.2] * 2 + [12.0, 14.0, 3.8, 8.0, 5.0, 8.0] * 2) * 1e6 * servo
    b = (
        np.array([0.24, 0.24, 0.064, 0.098] * 2 + [1.1, 1.1, 0.27, 0.62, 0.14, 0.29] * 2)
        * 1e6
        * np.sqrt(servo)
    )

    def command(i, m, observed):
        if adjust is not None:
            adjust(i, m, observed, q, dq, tau)
        u = tau[i] + a * (q[i, 7:] - observed.qpos[7:]) + b * (dq[i, 6:] - observed.qvel[6:])
        if disturb is not None:
            u = disturb(i, m, observed, u)
        return u

    return q, dq, tau, command


def forward(
    m,
    ref,
    t,
    *,
    servo=1.0,
    disturb=None,
    translation=None,
    adjust=None,
    execution=None,
    balance=None,
    external=None,
):
    """MuJoCo integration including unilateral contact and slip."""
    n = len(t)
    d = mj.MjData(m)
    dt = m.opt.timestep
    if abs(t[1] - dt) > 1.0e-8:
        raise ValueError("Different integration and sampling grids")
    q, dq, tau, command = joint_servo(ref, t, servo, adjust=adjust, disturb=disturb)
    d.qpos[:] = q[0]
    d.qvel[:] = dq[0]
    if translation is not None:
        d.qpos[:3] += translation
    feet = np.array([m.body("foot_" + k).id for k in "lr"])
    soles, pad, _ = sole_geometry(m)
    plane = m.geom("ground").id
    sides = {a: i for i, a in enumerate(feet)}
    caps = m.actuator_ctrlrange[:, 1]
    z = {
        k: np.zeros((n,) + s)
        for k, s in dict(
            qpos=(m.nq,),
            qvel=(m.nv,),
            tau=(m.nu,),
            request=(m.nu,),
            com=(3,),
            velocity=(3,),
            H=(3,),
            force=(2, 3),
            cop=(3,),
            moment=(3,),
            lowest=(2,),
            feet=(2, 3),
            soles=(2, 3, 3),
            ankle=(2, 3),
        ).items()
    }
    z.update(t=t, q_cmd=q, dq_cmd=dq, nominal=tau)
    if external is not None:
        if external.shape != (len(t), 3) or not np.isfinite(external).all():
            raise ValueError("Invalid external force history")
        z["external_N"] = external
    temp = np.empty(6)
    for i, clock in enumerate(t):
        if external is not None:
            d.xfrc_applied[1, :3] = external[i]
        mj.mj_step1(m, d)
        mj.mj_subtreeVel(m, d)
        previous = z["force"][i - 1, :, 2] if i and balance is not None else None
        observed = d
        if execution:
            observed = execution.observe(m, d, previous)
        elif balance is not None:
            balance.observe(i, float(d.time), previous, d.subtree_linvel[1], d.subtree_com[1, 2])
        u = command(i, m, observed)
        d.ctrl[:] = execution.dispatch(u) if execution else np.clip(u, -caps, caps)
        z["tau"][i] = d.ctrl
        z["request"][i] = u
        z["qpos"][i] = d.qpos
        z["qvel"][i] = d.qvel
        z["com"][i] = com = d.subtree_com[1].copy()
        z["velocity"][i] = d.subtree_linvel[1]
        z["H"][i] = d.subtree_angmom[1]
        z["ankle"][i] = d.xpos[feet]
        z["feet"][i] = pads(d, feet, soles)
        z["soles"][i] = d.xmat[feet].reshape(2, 3, 3)
        z["lowest"][i] = z["feet"][i, :, 2] - abs(d.xmat[feet, 6:8]) @ pad
        mj.mj_step2(m, d)
        for j, con in enumerate(d.contact):
            first = con.geom[0] == plane
            ident = m.geom_bodyid[con.geom[int(first)]]
            if ident not in sides:
                raise ArithmeticError(f"Fell at {clock:.4f} s, contacted {m.body(ident).name}")
            k = sides[ident]
            mj.mj_contactForce(m, d, j, temp)
            F = (1 if first else -1) * (temp[:3] @ con.frame.reshape(3, 3))
            z["force"][i, k] += F
            z["cop"][i] += con.pos * F[2]
            z["moment"][i] += np.cross(con.pos - com, F)
        z["cop"][i] /= max(1.0e-7, z["force"][i, :, 2].sum())
    if d.warning.number.any():
        raise ArithmeticError("MuJoCo warning")
    if execution:
        execution.complete(d)
    return z
