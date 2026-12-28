"""Reduced yaw model for trajectory screening, independent of forward integration.

Left and right arms move in opposite directions. Both legs spread laterally.
The assembly then has twofold rotational symmetry about its z axis. With
horizontal force couples H_z = I_z(q) psi_dot + K(q) beta_dot. The full 3-D
MuJoCo integration in simulate.py is the actual test of these predictions.
"""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.integrate import cumulative_simpson, simpson
from scipy.optimize import brentq

from .dynamics import G0, ISP, MAX_GIMBAL, MAX_RATE, MAX_THRUST, JetPair, Plan, motor_effort, reference


@dataclass(frozen=True)
class Prediction:
    geometric_deg: float
    jet_gain: float  # rad/(N s²)
    gimbal_deg: float
    yaw_rate: np.ndarray  # rad per unit normalized time
    jet_rate: np.ndarray


def predict(m, arm_deg, spread_deg, mount="hull", samples=801, duty=0.5):
    """Compute geometric phase and linear response to an on/off force couple."""
    a, l, t = (m.body(n) for n in ("arm_l", "leg_l", "trunk"))
    u = np.linspace(0, 1, samples)
    q, v, _ = reference(Plan("normalized", 1, arm_deg, spread_deg), u)
    beta, gamma = q[:, 0], q[:, 3]
    r, h = a.pos[1], l.pos[1]
    la, ll = -a.ipos[2], -l.ipos[2]
    ma, ml = float(a.mass[0]), float(l.mass[0])
    ia = a.inertia[0] * np.sin(beta) ** 2 + a.inertia[2] * np.cos(beta) ** 2
    il = l.inertia[1] * np.sin(gamma) ** 2 + l.inertia[2] * np.cos(gamma) ** 2
    inertia = (
        t.inertia[2]
        + 2 * (ia + ma * (r * r + (la * np.sin(beta)) ** 2))
        + 2 * (il + ml * (h + ll * np.sin(gamma)) ** 2)
    )
    k = 2 * ma * r * la * np.cos(beta)
    geometric_rate = -k * v[:, 0] / inertia
    gimbal = 0.0
    if mount == "wrist":
        lever = np.hypot(r, m.site("wrist_l").pos[2] * np.sin(beta))
        gimbal = np.arccos(np.clip(r * np.cos(beta) / lever, -1, 1)).max()
    elif mount == "ankle":
        lever = h - m.site("ankle_l").pos[2] * np.sin(gamma)
    elif mount == "rigid":
        lever = r * np.cos(beta)
    elif mount in ("hull", "off"):
        lever = m.site("hull_l").pos[1]
    else:
        raise ValueError("Expected an attitude control jet mount")
    # Mirror the angular impulse about mid-time. Lever and inertia are
    # symmetric. Integrate the smooth lever before clipping for coast.
    integral = cumulative_simpson(2 * np.broadcast_to(lever, u.shape), x=u, initial=0)
    h_jet = np.minimum(np.minimum(integral, integral[::-1]), np.interp(duty, u, integral))
    jet_rate = h_jet / inertia
    return Prediction(
        float(np.rad2deg(simpson(geometric_rate, x=u))),
        float(simpson(jet_rate, x=u)),
        float(np.rad2deg(gimbal)),
        geometric_rate,
        jet_rate,
    )


def solve_swing(m, target, spread, bound=70):
    """Return the shoulder amplitude that closes a pure yaw task."""

    def residual(arm):
        return predict(m, arm, spread).geometric_deg - abs(target)

    if residual(bound) < 0:
        return None
    return np.sign(target) * brentq(residual, 0, bound, xtol=1e-10)


@dataclass(frozen=True)
class Candidate:
    mount: str
    arm: float
    spread: float
    phase: float
    force_scale: float
    torque_scale: float
    rate_scale: float
    gimbal: float
    min_time: float
    duty: float

    def plan(self, name, duration=None):
        # Round *up* to the 20 ms grid for reproducible integrations.
        if duration is None:
            duration = np.ceil(self.min_time * 50 + 0.01) / 50
        if duration + 1e-8 < self.min_time:
            raise ValueError(f"Insufficient time for {name}, need {self.min_time:.4f} s")
        return Plan(
            name,
            float(duration),
            float(self.arm),
            float(self.spread),
            self.mount,
            float(self.force_scale / duration**2),
            duty=self.duty,
        )

    def fuel(self, duration):
        return 4 * self.duty * abs(self.force_scale) / (duration * ISP * G0)


def screen(m, target, arm, spread, mount, samples=101, duty=0.5):
    """Use time scaling to estimate exact motor and jet demands.

    At fixed shape path and final angle, velocities scale as 1/T, forces and
    torques as 1/T². The normalized inverse-dynamics samples here only rank
    candidates. Selected plans must pass the independent full forward run.
    """
    count = max(801, samples)
    out = predict(m, arm, spread, mount, count, duty)
    if out.gimbal_deg > np.rad2deg(MAX_GIMBAL) + 1e-8:
        return None
    residual = target - out.geometric_deg
    if mount == "off" and abs(residual) > 1e-6:
        return None
    if residual < -1e-7:  # skip deliberate over-rotation + counterthrust
        return None
    force_scale = 0 if mount == "off" else np.deg2rad(residual) / out.jet_gain
    u = np.linspace(0, 1, samples)
    omega = np.interp(u, np.linspace(0, 1, count), out.yaw_rate + force_scale * out.jet_rate)
    q, v, acc = reference(Plan("normalized", 1, arm, spread), u)
    d, mm = mj.MjData(m), np.empty((m.nv, m.nv))
    jets = JetPair(m, mount)
    peak = 0
    f_cmd = np.where(u <= duty, 1, np.where(u >= 1 - duty, -1, 0)) * force_scale
    for i, f in enumerate(f_cmd):
        # Uniform translations and global yaw angle do not affect the load.
        d.qpos[7:], d.qvel[6:], d.qvel[5] = q[i], v[i], omega[i]
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        jets.apply(m, d, f)
        torque = motor_effort(m, d, acc[i], mm)
        peak = max(peak, np.max(np.abs(torque)))
    rate = np.abs(v).max()
    cap = m.actuator_ctrlrange[:, 1].min()
    duration = max(np.sqrt(peak / cap), np.sqrt(abs(force_scale) / MAX_THRUST), rate / MAX_RATE)
    return Candidate(
        mount,
        arm,
        spread,
        out.geometric_deg,
        force_scale,
        peak,
        rate,
        out.gimbal_deg,
        float(duration),
        duty,
    )


def search(m, target=15, step=2.5):
    """Bounded search across feasible amplitudes. No claim of global optimality."""
    if not 0 < target or step <= 0:
        raise ValueError("Positive target and grid step required")
    pool = [screen(m, target, 0, 0, "hull")]
    for g in np.arange(step, 55.001, step):
        b = solve_swing(m, target, g)
        if b is not None:
            pool.append(screen(m, target, b, g, "off"))
        for b in np.arange(step, 70.001, step):
            for mount in ("hull", "ankle", "wrist"):
                candidate = screen(m, target, b, g, mount)
                if candidate is not None:
                    pool.append(candidate)
    return pool


def refined(m, candidate, target):
    """Recheck a selected grid point at higher temporal resolution."""
    c = candidate
    return screen(m, target, c.arm, c.spread, c.mount, 4001, c.duty)


def platform_prediction(m, shoulder, elbow, samples=2001, duty=0.5, controls=()):
    """Independent centroidal yaw reduction for the asymmetric two-link arm.

    Planar positions use complex numbers. Subtract translation of the moving
    COM before applying angular momentum conservation. MuJoCo is not used to
    prescribe the yaw in the forward runs.
    """
    t = np.linspace(0, 1, samples)
    q, v, _ = reference(Plan("normalized", 1, shoulder, elbow, motion="platform", controls=controls), t)
    b, f, c, base = (m.body(n) for n in ("boom", "forearm", "cargo", "trunk"))
    beta = q[:, 0]
    azimuth = beta + q[:, 1] + 2 * np.arctan2(f.quat[3], f.quat[0])
    w1, w2 = v[:, 0], v.sum(axis=1)
    e1, e2 = np.exp(1j * beta), np.exp(1j * azimuth)
    total = m.body_mass.sum()
    moment = base.inertia[2]
    p_sum = v_sum = internal = 0
    for link, l1, l2, w in [
        (b, b.ipos[0], 0, w1),
        (f, f.pos[0], f.ipos[0], w2),
        (c, f.pos[0], c.pos[0], w2),
    ]:
        mass = link.mass[0]
        p = b.pos[0] + l1 * e1 + l2 * e2
        vel = 1j * (l1 * w1 * e1 + l2 * w2 * e2)
        moment = moment + link.inertia[2] + mass * np.abs(p) ** 2
        internal = internal + link.inertia[2] * w + mass * (p.conj() * vel).imag
        p_sum = p_sum + mass * p
        v_sum = v_sum + mass * vel
    moment -= np.abs(p_sum) ** 2 / total
    internal -= (p_sum.conj() * v_sum).imag / total
    rate = -internal / moment
    jet_rate = 2 * m.site("hull_l").pos[1] * np.minimum(np.minimum(t, 1 - t), duty) / moment
    return Prediction(
        float(np.rad2deg(simpson(rate, x=t))), float(simpson(jet_rate, x=t)), 0.0, rate, jet_rate
    )


def platform_candidate(m, target, shoulder, elbow, mount="off", samples=1001, controls=()):
    """Same inverse-dynamics and timing test as for the symmetric vehicle."""
    out = platform_prediction(m, shoulder, elbow, samples, controls=controls)
    residual = target - out.geometric_deg
    if mount == "off" and abs(residual) > 1e-5:
        raise ValueError("The arm path does not reach this target")
    force_scale = 0 if mount == "off" else np.deg2rad(residual) / out.jet_gain
    t = np.linspace(0, 1, samples)
    q, v, a = reference(Plan("normalized", 1, shoulder, elbow, motion="platform", controls=controls), t)
    omega = out.yaw_rate + force_scale * out.jet_rate
    jets = JetPair(m, mount)
    d, mm = mj.MjData(m), np.empty((m.nv, m.nv))
    peak = 0
    for i in range(samples):
        d.qpos[7:], d.qvel[6:], d.qvel[5] = q[i], v[i], omega[i]
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        jets.apply(m, d, force_scale if t[i] < 0.5 else -force_scale)
        peak = max(peak, np.max(np.abs(motor_effort(m, d, a[i], mm))))
    rate = np.abs(v).max()
    cap = m.actuator_ctrlrange[:, 1].min()
    duration = max(np.sqrt(peak / cap), np.sqrt(abs(force_scale) / MAX_THRUST), rate / MAX_RATE)
    return Candidate(
        mount, shoulder, elbow, out.geometric_deg, force_scale, peak, rate, 0, float(duration), 0.5
    )
