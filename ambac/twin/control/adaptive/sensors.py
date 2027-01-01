"""A hull accelerometer and calibrated optical markers. No simulator velocities."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..gate import ControlError
from ..packet import frozen
from .body import PERIOD, STEP, Sample, tool


def locked(a):
    a = np.asarray(a, float)
    return frozen(a, a.shape)


@dataclass(frozen=True)
class Picture:
    t: float
    base: np.ndarray
    attitude: np.ndarray
    angles: np.ndarray
    visible: tuple
    tip: np.ndarray | None
    target: np.ndarray | None

    def calibrated(self, count):
        return (
            np.isfinite(self.t)
            and self.base.shape == (3,)
            and self.angles.shape == (count,)
            and len(self.visible) == count
            and all(type(v) is bool for v in self.visible)
            and self.attitude.shape == (4,)
            and abs(np.linalg.norm(self.attitude) - 1.0) <= 1e-5
            and all(v is None or v.shape == (3,) for v in (self.tip, self.target))
        )

    @classmethod
    def restore(cls, data):
        return cls(
            float(data["time_s"]),
            locked(data["base_m"]),
            locked(data["attitude_wxyz"]),
            locked(data["angle_rad"]),
            tuple(data["visible"]),
            None if data["tip_m"] is None else locked(data["tip_m"]),
            None if data["object_m"] is None else locked(data["object_m"]),
        )

    def export(self):
        return dict(
            time_s=self.t,
            base_m=self.base.tolist(),
            attitude_wxyz=self.attitude.tolist(),
            angle_rad=self.angles.tolist(),
            visible=list(self.visible),
            tip_m=None if self.tip is None else self.tip.tolist(),
            object_m=None if self.target is None else self.target.tolist(),
        )


@dataclass(frozen=True)
class Probe:
    picture: Picture
    before: np.ndarray
    after: np.ndarray
    change: np.ndarray
    samples: tuple | None = None  # None only in legacy edge-only recordings.

    @classmethod
    def restore(cls, data):
        return cls(
            Picture.restore(data["picture"]),
            locked(data["accel_before_m_s2"]),
            locked(data["accel_after_m_s2"]),
            locked(data["change_Nm"]),
            tuple((float(r["time_s"]), locked(r["accel_m_s2"])) for r in data["samples"])
            if "samples" in data
            else None,
        )

    def export(self):
        return dict(
            picture=self.picture.export(),
            accel_before_m_s2=self.before.tolist(),
            accel_after_m_s2=self.after.tolist(),
            change_Nm=self.change.tolist(),
            samples=[dict(time_s=t, accel_m_s2=a.tolist()) for t, a in self.samples or ()],
        )


class Instruments:
    """This is the only adapter touching marker locations and the accelerometer.

    Body markers give the relative rotations of adjacent links. An invisible
    channel holds the calibrated rest angle and is explicitly marked invalid.
    Its visibility is never a mass or fault label.
    """

    def __init__(self, plant, nominal, *, seed=0, noise=None, occluded=()):
        m = plant.m
        self.m = m
        self.rng = np.random.default_rng(seed)
        # Optional intermediate readings do not change any paired camera,
        # command-edge or feedback noise draws.
        self.intermediate = np.random.default_rng(np.random.SeedSequence(seed, spawn_key=(1,)))
        self.noise = noise or {}
        self.nominal = nominal
        self.address = np.array([nominal.names.index(name) for name in plant.names], int)
        self.child = m.jnt_bodyid[1 : 1 + m.nu]
        self.parent = m.body_parentid[self.child]
        self.axes = m.jnt_axis[1 : 1 + m.nu]
        if np.any(m.body_quat[self.child, 1:]) or np.any(m.qpos0[7 : 7 + m.nu]):
            raise ValueError("Uncalibrated marker orientation")
        self.visible = tuple(name in plant.names and name not in occluded for name in nominal.names)
        self.tool = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "fore_r")
        self.cargo = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "cargo")
        if "tip" in occluded:
            self.tool = -1
        if "object" in occluded:
            self.cargo = -1
        self.marker = np.asarray(tool(nominal.craft))
        self.d = plant.d

    def sense(self, a, channel):
        sigma = self.noise.get(channel, 0)
        return locked(a + self.rng.normal(0, sigma, np.shape(a)) if sigma else a)

    def picture(self):
        d = self.d
        mj.mj_kinematics(self.m, d)
        a, b = d.xquat[self.parent], d.xquat[self.child]
        vector = a[:, 0, None] * b[:, 1:] - b[:, 0, None] * a[:, 1:] - np.cross(a[:, 1:], b[:, 1:])
        theta = 2 * np.arctan2((vector * self.axes).sum(axis=1), (a * b).sum(axis=1))
        q = self.nominal.craft.q.copy()
        q[self.address] = (theta + np.pi) % (2 * np.pi) - np.pi
        q[~np.array(self.visible)] = self.nominal.craft.q[~np.array(self.visible)]
        tip = None
        if self.tool >= 0:
            tip = self.sense(
                d.xpos[self.tool] + d.xmat[self.tool].reshape(3, 3) @ self.marker, "position_m"
            )
        target = None if self.cargo < 0 else self.sense(d.xpos[self.cargo], "position_m")
        att = Rotation.from_quat(d.xquat[1], scalar_first=True)
        if sigma := self.noise.get("angle_rad", 0):
            att = att * Rotation.from_rotvec(self.rng.normal(0, sigma, 3))
        return Picture(
            float(d.time),
            self.sense(d.xpos[1], "position_m"),
            locked(att.as_quat(scalar_first=True)),
            self.sense(q, "angle_rad"),
            self.visible,
            tip,
            target,
        )

    def acceleration(self, *, interior=False):
        mj.mj_forward(self.m, self.d)
        if interior:
            reading = self.d.sensor("inertial").data
            sigma = self.noise.get("accel_m_s2", 0.0)
            return locked(reading + self.intermediate.normal(0, sigma, 3))
        return self.sense(self.d.sensor("inertial").data, "accel_m_s2")


def estimate_state(history, indices, *, contact=False, smooth=False):
    """One-sided optical derivative at the current tick, using no future frame."""
    a, b, c = history[-3:]
    h = c.t - b.t
    if h <= 0 or abs(b.t - a.t - h) > 1e-9:
        raise ControlError("Optical history is not consecutive")
    if not all(p.visible[j] for p in (a, b, c) for j in indices):
        raise ControlError("Unobserved surviving joint")

    def diff(x, y, z):
        return ((x - z) - 4 * (y - z)) / (2 * h)

    rots = Rotation.from_quat([p.attitude for p in (a, b, c)], scalar_first=True)
    residual = (rots[-1].inv() * rots[:2]).as_rotvec()
    omega = (residual[0] - 4 * residual[1]) / (2 * h)
    q = np.r_[c.base, c.attitude, c.angles[indices]]
    v = np.r_[diff(a.base, b.base, c.base), omega, diff(a.angles, b.angles, c.angles)[indices]]
    if contact:
        if any(p.target is None for p in (a, b, c)):
            raise ControlError("Lost object track")
        # The inertial ball is isotropic, with forces through its centre.
        q = np.r_[q, c.target, 1.0, 0.0, 0.0, 0.0]
        v = np.r_[v, diff(a.target, b.target, c.target), np.zeros(3)]
    if contact and smooth:
        # One complete, constant-torque optical interval for a rate-dependent load.
        recent = history[-round(PERIOD / STEP) - 1 :]
        x = np.array([r.t - c.t for r in recent])
        if len(x) != round(PERIOD / STEP) + 1 or np.max(abs(np.diff(x) - STEP)) > 1e-9:
            raise ControlError("Missing velocity samples")
        orientation = Rotation.from_quat([r.attitude for r in recent], scalar_first=True)
        data = np.column_stack(
            (
                [r.base for r in recent],
                (orientation[-1].inv() * orientation).as_rotvec(),
                [r.angles[indices] for r in recent],
                [r.target for r in recent],
            )
        )
        basis = np.column_stack((np.ones(len(x)), x, x * x))
        v[:-3] = np.linalg.lstsq(basis, data - data[-1], rcond=None)[0][1]
    return Sample(locked(q), locked(v), c.t)


class Tracker:
    """Correct predictions from the previous command with fresh optical innovations.

    The replica uses the fitted inertia. Average motion-compensated position
    readings over the last complete interval before adjusting the velocity.
    This avoids differentiating individual noisy frames at 200 Hz.
    """

    def __init__(self, estimate, state, *, tracking_window=None):
        self.body = estimate.body
        self.indices = estimate.indices
        self.tracking_window = tracking_window
        self.state = state
        self.max_innovation = 0.0
        self.acceleration = None
        self.radial = None

    def radial_response(self):
        """Linear acceleration per newton at the predicted end of this interval."""
        b = self.body
        m, d = b.m, b.d
        tip = d.site("line_origin").xpos
        line = d.site("line_end").xpos - tip
        length = np.linalg.norm(line)
        if length < 0.05:
            return None
        normal = line / length
        J = np.empty((3, m.nv))
        mj.mj_jac(m, d, J, None, tip, m.body(b.fixture.mount).id)
        mj.mj_fullM(m, d, b.M)
        gain = d.xmat[1].reshape(3, 3).T @ np.linalg.solve(b.M, J.T @ normal)[:3]
        return gain, -float(d.qfrc_passive[-6:-3] @ normal)

    def advance(self, frames, tau, *, settling=0):
        b = self.body
        sample = self.state
        if len(frames) != round(PERIOD / STEP) or any(
            not np.isfinite(frame.t) or abs(frame.t - sample.t - i * STEP) > 1e-8
            for i, frame in enumerate(frames, 1)
        ):
            raise ControlError("Lost feedback interval")
        if any(not all(frame.visible[j] for j in self.indices) for frame in frames):
            raise ControlError("Lost joint track")
        if b.fixture.contact and any(frame.target is None for frame in frames):
            raise ControlError("Lost object track")
        b.reset(sample)
        d = b.d
        d.ctrl[:] = tau
        errors = []
        frames_at = []
        for pic in frames:
            steps = round((pic.t - d.time) / b.m.opt.timestep)
            if steps < 1 or abs(pic.t - d.time - steps * b.m.opt.timestep) > 1e-9:
                raise ControlError("Unaligned feedback sample")
            mj.mj_step(b.m, b.d, nstep=steps)
            frames_at.append(d.qpos[3:7].copy())
            delta = np.empty(b.m.nv)
            delta[:3] = pic.base - d.qpos[:3]
            delta[6 : 6 + b.n] = pic.angles[self.indices] - d.qpos[7 : 7 + b.n]
            if b.fixture.contact:
                delta[-6:-3] = pic.target - d.qpos[-7:-4]
                delta[-3:] = 0
            errors.append(delta)
        errors = np.array(errors)
        b.forward()
        self.acceleration = d.sensor("inertial").data.copy()
        # Evaluate the force gain at exactly the same state as the prediction,
        # before applying the optical innovation to the local model.
        self.radial = self.radial_response() if b.fixture.contact else None
        predicted = Rotation.from_quat(frames_at, scalar_first=True)
        observed = Rotation.from_quat([p.attitude for p in frames], scalar_first=True)
        errors[:, 3:6] = (predicted.inv() * observed).as_rotvec()
        innovation = errors.mean(axis=0)
        self.max_innovation = max(self.max_innovation, float(np.max(abs(innovation[3 : 6 + b.n]))))
        dt = d.time - sample.t
        # During the final free settling phase the remaining acceleration
        # vanishes. Extend the regression window instead of chasing noise.
        n = 6 + max(0, settling - 5)
        if self.tracking_window is not None:
            n = min(n, self.tracking_window)
        alpha = 2 * (2 * n - 1) / (n * (n + 1))
        beta = 6 / (n * (n + 1))
        mj.mj_integratePos(b.m, d.qpos, innovation, alpha)
        d.qvel[:] += beta * innovation / dt
        self.state = Sample.read(d)
        return self.state
