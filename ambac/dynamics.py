"""Reference motions and actual point forces for the MuJoCo free flyer.

All angles are in radians internally. Positions and velocities of the free base
are never prescribed. Symmetry in yaw experiments is a result of the commanded
joint paths and mass distribution, not a constraint on base motion.
"""

from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np

from . import continuous, splines

XML = Path(__file__).with_name("vehicle.xml")
G0 = 9.80665
ISP = 220.0  # s, assumed constant for converting impulse to mass
MAX_THRUST = 1_000.0  # N for each of the two opposing RCS pods
MAX_RATE = np.deg2rad(90.0)
MAX_GIMBAL = np.deg2rad(55.0)
JOINTS = ("shoulder_l", "shoulder_r", "hip_pitch_l", "hip_spread_l", "hip_pitch_r", "hip_spread_r")


def load_model(
    dt=0.004,
    arm_factor=1.0,
    *,
    platform=False,
    payload=5000,
    torque_limit=100_000.0,
    bus_factor=1.0,
    wheel=False,
):
    """Scale both arm masses and inertias, transfer mass from/to trunk."""
    xml = XML.with_name("platform.xml") if platform else XML
    if wheel:
        if platform or arm_factor != 1:
            raise ValueError("Wheel is a separate benchmark model")
        xml = XML.with_name("wheel.xml")
    model = mj.MjModel.from_xml_path(str(xml))
    if torque_limit <= 0 or bus_factor <= 0 or not 0 <= payload <= 20000:
        raise ValueError("Invalid torque, bus mass factor or payload")
    model.actuator_ctrlrange[:] = [-torque_limit, torque_limit]
    if not (0 < arm_factor < 3.5 and dt > 0):
        raise ValueError("Invalid timestep or arm mass factor")
    model.opt.timestep = dt
    if wheel:
        return model
    if platform:
        if arm_factor != 1:
            raise ValueError("Use payload to vary platform mass distribution")
        cargo = model.body("cargo").id
        model.body_mass[cargo] *= payload / 5000
        model.body_inertia[cargo] *= payload / 5000
        bus = model.body("trunk").id
        model.body_mass[bus] *= bus_factor
        model.body_inertia[bus] *= bus_factor
        mj.mj_setConst(model, mj.MjData(model))
        return model
    if arm_factor != 1:
        trunk, left, right = [model.body(n).id for n in ("trunk", "arm_l", "arm_r")]
        scale = 1 - 2 * (arm_factor - 1) * model.body_mass[left] / model.body_mass[trunk]
        for i, factor in [(trunk, scale), (left, arm_factor), (right, arm_factor)]:
            model.body_mass[i] *= factor
            model.body_inertia[i] *= factor
        mj.mj_setConst(model, mj.MjData(model))
    assert model.nv == 12 and tuple(model.joint(i + 1).name for i in range(6)) == JOINTS
    assert tuple(model.actuator(i).name for i in range(6)) == JOINTS
    return model


@dataclass(frozen=True)
class Plan:
    name: str
    duration: float
    arm_deg: float = 0
    spread_deg: float = 0
    mount: str = "off"  # off, hull, ankle, wrist, rigid, main
    force: float = 0  # peak thrust per active nozzle, N
    motion: str = "yaw"  # yaw, pitch, hold, platform (spread_deg = elbow travel)
    cycles: int = 1
    duty: float = 0.5  # fraction per acceleration or braking pulse

    controls: tuple[float, ...] = ()  # optional 21 x 2 spline polygon, radians

    fourier: tuple[float, ...] = ()
    ramp: float = 0.05

    def __post_init__(self):
        if self.mount not in {"off", "hull", "ankle", "wrist", "rigid", "main"}:
            raise ValueError(f"Unknown jet mount: {self.mount}")
        if self.motion not in {"yaw", "pitch", "hold", "platform", "wheel"}:
            raise ValueError(f"Unknown motion: {self.motion}")
        if self.mount == "off" and self.force != 0:
            raise ValueError("Nonzero thrust needs a jet mount")
        if self.mount != "main" and abs(self.force) > MAX_THRUST + 1e-6:
            raise ValueError("RCS force exceeds hardware limit")
        if not 0 < self.duty <= 0.5:
            raise ValueError("RCS pulse fraction must lie in (0, 0.5]")
        if self.duration <= 0 or self.cycles < 1 or int(self.cycles) != self.cycles:
            raise ValueError("Invalid duration or cycle count")


def platform_path(plan, u):
    """Rounded rectangular shoulder/elbow cycle with C² quintic ramps."""

    def ramp(start, end):
        span = end - start
        x = np.clip((u - start) / span, 0, 1)
        k = plan.cycles / (plan.duration * span)
        return np.stack(
            [
                x**3 * (10 - 15 * x + 6 * x * x),
                30 * k * x * x * (1 - x) ** 2,
                60 * k * k * x * (1 - x) * (1 - 2 * x),
            ]
        )

    shoulder = ramp(0, 0.26) - 2 * ramp(0.24, 0.76) + ramp(0.74, 1)
    elbow = ramp(0.12, 0.38) - ramp(0.62, 0.88)
    return np.stack([np.deg2rad(plan.arm_deg) * shoulder, -np.deg2rad(plan.spread_deg) * elbow], axis=-1)


def reference(plan, u):
    """Return q, dq/dt, d²q/dt² for all hinges. u is normalized time.

    beta = -B sin²(pi u) sin(2 pi u) / (3 sqrt(3)/8)
    gamma = G sin⁴(pi u). Position, speed and acceleration all close.
    """
    u = np.asarray(u)
    if plan.fourier:
        return continuous.path(plan, u)
    if plan.controls:
        path = splines.path(plan.controls, u, plan.cycles, plan.duration)
        if plan.motion == "platform":
            return path
        beta, gamma = path[..., 0], path[..., 1]
        zeros = np.zeros_like(beta)
        return np.stack([beta, -beta, zeros, gamma, zeros, gamma], axis=-1)
    if plan.motion == "platform":
        return platform_path(plan, (u * plan.cycles) % 1)
    phase = 2 * np.pi * u * plan.cycles
    a = -np.deg2rad(plan.arm_deg) / (3 * np.sqrt(3) / 8)
    g = np.deg2rad(plan.spread_deg)
    w = 2 * np.pi * plan.cycles / plan.duration
    c, s = np.cos(phase), np.sin(phase)
    c2, s2 = np.cos(2 * phase), np.sin(2 * phase)
    beta = a * np.stack([s / 2 - s2 / 4, w * (c - c2) / 2, w * w * (-s / 2 + s2)])
    gamma = g * np.stack([(3 - 4 * c + c2) / 8, w * (s / 2 - s2 / 4), w * w * (c - c2) / 2])
    zeros = np.zeros_like(beta)
    if plan.motion == "pitch":
        return np.stack([beta, beta, gamma, zeros, gamma, zeros], axis=-1)
    if plan.motion in ("hold", "wheel"):
        # A non-returning, one-way arm sweep. Smooth quintic, from 0 to -B.
        v, t = u, plan.duration
        beta = -np.deg2rad(plan.arm_deg) * np.stack(
            [
                v**3 * (10 - 15 * v + 6 * v * v),
                30 * v * v * (1 - v) ** 2 / t,
                60 * v * (1 - v) * (1 - 2 * v) / t**2,
            ]
        )
        if plan.motion == "wheel":
            return beta[..., None]
        gamma = zeros
    return np.stack([beta, -beta, zeros, gamma, zeros, gamma], axis=-1)


def jet_profile(plan, u):
    """Pulse commands. Evaluate RCS at step midpoints to align switches."""
    if plan.mount == "main":
        return plan.force * np.sin(np.pi * u) ** 2
    phase = (plan.cycles * u) % 1
    return plan.force * np.where(phase < plan.duty, 1, np.where(phase >= 1 - plan.duty, -1, 0))


class JetPair:
    """A bidirectional RCS pair. Negative sign selects opposite physical nozzles.

    Wrist mode uses ideal gimbals to make horizontal tangents. Rigid mode
    demonstrates the unintended force when the same units just follow the arms.
    Each jet's actual link and current site position enter mj_applyFT.
    """

    def __init__(self, m, mount):
        self.mount = mount
        self.base = m.body("trunk").id
        tag = {"off": "hull", "rigid": "wrist"}.get(mount, mount)
        self.sites = [m.site(tag + "_" + side).id for side in ("l", "r")]
        self.bodies = [int(m.site_bodyid[i]) for i in self.sites]
        self.forces = np.zeros((2, 3))
        self.zero = np.zeros(3)

    def apply(self, m, d, thrust):
        d.qfrc_applied.fill(0)
        if self.mount == "off":
            return
        rotation = d.xmat[self.base].reshape(3, 3)
        if self.mount == "wrist":
            # Use the current 3-D positions, not the reference hinge angles.
            r = d.site_xpos[self.sites[0]] - d.site_xpos[self.sites[1]]
            tangent = np.cross(rotation[:, 2], r)
            self.forces[0] = thrust * tangent / np.linalg.norm(tangent)
            self.forces[1] = -self.forces[0]
        elif self.mount == "main":
            self.forces[:] = thrust * rotation[:, 0]
        else:
            for j, site in enumerate(self.sites):
                self.forces[j] = (2 * j - 1) * thrust * d.site_xmat[site, ::3]
        for site, body, force in zip(self.sites, self.bodies, self.forces, strict=True):
            mj.mj_applyFT(m, d, force, self.zero, d.site_xpos[site], body, d.qfrc_applied)


def motor_effort(m, d, acc, mass):
    """Inverse dynamics for joints, eliminating the *unactuated* first 6 DOF.

    This returns hinge torques only. The base acceleration here is a prediction
    for computing joint loads. mj_step integrates the entire system separately.
    """
    mj.mj_fullM(m, d, mass)
    residual = mass[:, 6:] @ acc + d.qfrc_bias - d.qfrc_passive - d.qfrc_applied
    free_acc = np.linalg.solve(mass[:6, :6], -residual[:6])
    return mass[6:, :6] @ free_acc + residual[6:]


class Controller:
    """Recompute motor torque and jet directions at every RK4 evaluation."""

    def __init__(self, m, plan, steps):
        self.steps = steps
        self.frequency = max(18.0, 18.0 * plan.cycles / plan.duration)
        u = np.linspace(0, 1, 2 * steps + 1)  # RK4 substeps occur at 0, 1/2, 1/2, 1
        self.path = reference(plan, u)
        if self.path.shape[-1] != m.nu:
            raise ValueError("Model and requested motion have different hinge counts")
        if plan.mount not in ("off", "main"):
            n_on = steps * plan.duty / plan.cycles
            if steps % plan.cycles or abs(n_on - round(n_on)) > 1e-7:
                raise ValueError("Align pulse edges with integration steps")
        self.main = plan.mount == "main"
        self.thrust = jet_profile(plan, u if self.main else (np.arange(steps) + 0.5) / steps)
        self.jets = JetPair(m, plan.mount)
        self.setup(m)

    def setup(self, m):
        self.step = 0
        self.time0 = 0.0
        self.stage = None
        self.integrals = np.zeros(10)
        self.limits = m.actuator_ctrlrange[:, 1]
        self.mass = np.empty((m.nv, m.nv))
        self.peak_request = np.zeros(m.nu)
        self.peak_positive_power = 0.0

    def apply_jets(self, m, d, i):
        # During a single integration step all four RK evaluations use
        # the same pulse, including the last evaluation at a switching edge.
        thrust = (
            self.thrust[i] if self.main else (self.thrust[self.step] if self.step < self.steps else 0.0)
        )
        self.jets.apply(m, d, thrust)
        return 2 * abs(thrust)

    def joint_effort(self, m, d, acc):
        return motor_effort(m, d, acc, self.mass)

    def reference_at(self, i):
        return self.path[:, i]

    def __call__(self, m, d):
        i = min(round(2 * (d.time - self.time0) / m.opt.timestep), 2 * self.steps)
        thrust = self.apply_jets(m, d, i)
        q, v, a = self.reference_at(i)
        freq = self.frequency  # critically damped tracking feedback, rad/s
        acc = a + (2 * freq) * (v - d.qvel[6:]) + freq**2 * (q - d.qpos[7:])
        effort = self.joint_effort(m, d, acc)
        self.peak_request = np.maximum(self.peak_request, np.abs(effort))
        d.ctrl[:] = effort  # MJCF motor control limits applied by MuJoCo
        if self.stage is not None:
            w = self.weights[self.stage]
            self.stage += 1
            # Independent impulse/work quadrature using actual RK4 stages.
            y = self.integrals
            if thrust != 0:
                frc = self.jets.forces
                r = d.site_xpos[self.jets.sites] - d.subtree_com[self.jets.base]
                y[:3] += w * frc.sum(axis=0)
                y[3:6] += w * np.cross(r, frc).sum(axis=0)
                y[6] += w * thrust
                y[7] += w * np.dot(d.qfrc_applied, d.qvel)
            pw = np.clip(effort, -self.limits, self.limits) * d.qvel[6:]
            y[8] += w * pw.sum()
            positive = np.maximum(pw, 0).sum()
            self.peak_positive_power = max(self.peak_positive_power, positive)
            y[9] += w * positive
