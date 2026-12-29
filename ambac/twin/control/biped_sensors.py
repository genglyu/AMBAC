"""Causal base estimation from IMU, encoder, foot load and delayed pose samples.

The simulated transducers and the observer share the calibrated geometry.
Only the transducer reads a measurement port on the execution plant.
"""

from collections import deque
from dataclasses import asdict, dataclass
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..common import G0
from ..condition import checked, number
from ..ms_gravity import model
from ..ms_stride import EFFORT
from ..surface import xml
from .gate import ControlError
from .session import NS

# An optical fix must remain young through the *end* of the next command.
HORIZON_NS = 50_000_000
FUSION_GAINS = dict(position=0.2, velocity=0.02, attitude=0.1)


@dataclass(frozen=True)
class Calibration:
    frame_ms: int = 10
    delay_ms: int = 5
    position_m: float = 0.0001
    orientation_rad: float = 0.00002
    acceleration_m_s2: float = 0.02
    gyro_rad_s: float = 0.0002
    angle_rad: float = 0.00001
    rate_rad_s: float = 0.0002
    load_BW: float = 0.001

    def __post_init__(self):
        for name, value in asdict(self).items():
            if name.endswith("_ms"):
                if type(value) is not int or not (int(name == "frame_ms") <= value <= 1000):
                    raise ValueError(f"Invalid {name}")
            else:
                number(value, name, 0.0)

    @classmethod
    def parse(cls, data):
        return cls(**checked(data, asdict(cls()), "biped sensors"))

    def grid(self, dt_ns):
        period, delay = self.frame_ms * 1_000_000, self.delay_ms * 1_000_000
        if period % dt_ns or delay % dt_ns:
            raise ValueError("Incompatible sensor grid")
        return period // dt_ns, delay // dt_ns


def instrumented_vehicle(body, dt):
    """Add measurement sites only. Use the same surface and carrier XML."""
    if isinstance(body, str):
        source = model(body)[1]
    else:
        from ..ms_carrier import loaded

        source = loaded(body)[0]
    root = ET.fromstring(xml(G0, 0.7, dt, source=source))
    hull = root.find("worldbody/body")
    ET.SubElement(hull, "site", name="imu", pos="0 0 0", size="0.001")
    sensors = ET.SubElement(root, "sensor")
    ET.SubElement(sensors, "gyro", name="gyro", site="imu")
    ET.SubElement(sensors, "accelerometer", name="accel", site="imu")
    ET.SubElement(sensors, "framepos", name="position", objtype="site", objname="imu")
    ET.SubElement(sensors, "framequat", name="orientation", objtype="site", objname="imu")
    for kind in ("jointpos", "jointvel"):
        for joint in hull.iter("joint"):
            name = joint.get("name")
            ET.SubElement(sensors, kind, joint=name, name=f"{kind}.{name}")
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    m.actuator_ctrlrange[:] = np.column_stack([-EFFORT, EFFORT])
    if m.nsensordata != 13 + 2 * m.nu or not np.array_equal(
        m.sensor_objid[4:].reshape(2, -1), np.tile(np.arange(1, m.nu + 1), (2, 1))
    ):
        raise ValueError("Unknown sensor mapping")
    return m


def allocate(count, n):
    return dict(
        sampled_ns=np.zeros(count, dtype=np.int64),
        interval_start_ns=np.full(count, -1, dtype=np.int64),
        gyro_rad_s=np.zeros((count, 3)),
        acceleration_m_s2=np.zeros((count, 3)),
        angle_rad=np.zeros((count, n)),
        rate_rad_s=np.zeros((count, n)),
        pressure_N=np.zeros((count, 2)),
        optical_ns=np.full(count, -1, dtype=np.int64),
        optical_pose=np.zeros((count, 7)),
    )


class Transducers:
    """Read native ports. Only complete past intervals supply acceleration and load."""

    def __init__(self, m, calibration, count, seed, blackout):
        if type(seed) is not int or seed < 0:
            raise ValueError("Expected a non-negative sensor seed")
        self.seed = seed
        self.calibration = c = calibration
        self.ns = round(m.opt.timestep * NS)
        self.period, self.delay = c.grid(self.ns)
        self.blackout = None
        if blackout is not None:
            start, length = blackout
            a = number(start, "blackout start", 0.0)
            b = number(length, "blackout duration", m.opt.timestep)
            self.blackout = (round(a * NS), round((a + b) * NS))
        self.pending = deque()
        self.log = allocate(count, m.nu)
        self.n = m.nu
        scales = np.repeat(
            [
                c.gyro_rad_s,
                c.acceleration_m_s2,
                c.angle_rad,
                c.rate_rad_s,
                c.load_BW * m.body_mass.sum() * G0,
            ],
            [3, 3, self.n, self.n, 2],
        )
        inertial, optical = np.random.SeedSequence(seed).spawn(2)
        self.noise = np.random.default_rng(inertial).normal(0, scales, (count, len(scales)))
        self.optical = np.random.default_rng(optical)

    def capture(self, i, now, ports, pressure):
        """Sampling times are on the execution clock. No qpos, qvel or COM input."""
        if now != i * self.ns or (i == 0) != (pressure is None):
            raise ControlError("Missing sensor interval")
        c, z = self.calibration, self.log
        n, e = self.n, self.noise[i]
        z["sampled_ns"][i] = now
        z["gyro_rad_s"][i] = ports[:3] + e[:3]
        z["angle_rad"][i] = ports[13 : 13 + n] + e[6 : 6 + n]
        z["rate_rad_s"][i] = ports[13 + n :] + e[6 + n : -2]
        if i:
            if np.shape(pressure) != (2,) or not np.isfinite(pressure).all() or min(pressure) < -1e-6:
                raise ControlError("Invalid foot transducer interval")
            z["interval_start_ns"][i] = now - self.ns
            # mj_step1 has refreshed position and velocity sensors. The
            # accelerometer still describes the previous completed mj_step2.
            z["acceleration_m_s2"][i] = ports[3:6] + e[3:6]
            z["pressure_N"][i] = np.maximum(0.0, pressure + e[-2:])
        if i % self.period == 0:
            pos = ports[6:9] + self.optical.normal(0, c.position_m, 3)
            att = Rotation.from_quat(ports[9:13], scalar_first=True)
            att *= Rotation.from_rotvec(self.optical.normal(0, c.orientation_rad, 3))
            if self.blackout is None or not self.blackout[0] <= now < self.blackout[1]:
                self.pending.append((i + self.delay, now, np.r_[pos, att.as_quat(scalar_first=True)]))
        if self.pending and self.pending[0][0] == i:
            _, z["optical_ns"][i], z["optical_pose"][i] = self.pending.popleft()


class BaseObserver:
    """Correct integrated acceleration and gyro using a delayed optical pose.

    The initial handoff is known. Estimate motion on a private kinematic copy.
    A camera image is compared to the predicted pose at exposure, not arrival.
    Propagate that correction to the current state and pending predictions.
    """

    def __init__(self, m, state, calibration):
        self.m = m
        self.d = mj.MjData(m)
        self.d.qpos[:] = state["qpos"]
        self.d.qvel[:] = state["qvel"]
        self.ns = round(m.opt.timestep * NS)
        self.period, self.delay = calibration.grid(self.ns)
        self.history = {}
        self.index = -1
        self.last_image = -1
        self.latest = 0
        self.frames = 0
        self.world = np.empty(3)
        self.pressure = None

    def correct(self, now, exposure, pose):
        if (
            exposure <= self.last_image
            or exposure not in self.history
            or now - exposure != self.ns * self.delay
            or not np.isfinite(pose).all()
            or abs(np.linalg.norm(pose[3:]) - 1.0) > 1e-6
        ):
            raise ControlError("Invalid or repeated optical fix")
        old = self.history[exposure]
        step = max(self.ns * self.period, exposure - self.latest) / NS
        delta = pose[:3] - old[:3]
        rot = Rotation.from_quat([pose[3:], old[3:]], scalar_first=True)
        error = (rot[0] * rot[1].inv()).as_rotvec()
        if np.linalg.norm(delta) > 0.05 or np.linalg.norm(error) > 0.01:
            raise ControlError("Optical fix contradicts inertial motion")
        correction = Rotation.from_rotvec(FUSION_GAINS["attitude"] * error).as_quat(scalar_first=True)
        dv = delta * (FUSION_GAINS["velocity"] / step)

        def apply(t, q):
            q[:3] += FUSION_GAINS["position"] * delta + ((t - exposure) / NS) * dv
            mj.mju_mulQuat(q[3:7], correction, q[3:7].copy())

        apply(now, self.d.qpos)
        self.d.qvel[:3] += dv
        for t, pending in self.history.items():
            if t > exposure:
                apply(t, pending)
        self.latest = self.last_image = exposure
        self.frames += 1

    def advance(self, i, z):
        now = int(z["sampled_ns"][i])
        if (
            i != self.index + 1
            or now != i * self.ns
            or z["interval_start_ns"][i] != (now - self.ns if i else -1)
        ):
            raise ControlError("Missing or repeated inertial interval")
        d, m = self.d, self.m
        dt = m.opt.timestep
        d.time = now / NS
        d.qpos[7:] = z["angle_rad"][i]
        d.qvel[6:] = z["rate_rad_s"][i]
        d.qvel[3:6] = z["gyro_rad_s"][i]
        if i:
            mj.mju_rotVecQuat(self.world, z["acceleration_m_s2"][i], d.qpos[3:7])
            d.qvel[:3] += dt * (self.world + m.opt.gravity)
            d.qpos[:3] += dt * d.qvel[:3]
            mj.mju_quatIntegrate(d.qpos[3:7], d.qvel[3:6], dt)
            self.pressure = z["pressure_N"][i]
            if not np.isfinite(self.pressure).all() or min(self.pressure) < 0:
                raise ControlError("Invalid pressure observation")
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise ControlError("Invalid base observation")
        if i % self.period == 0:
            self.history[now] = d.qpos[:7].copy()
        sample = int(z["optical_ns"][i])
        if sample != -1:
            self.correct(now, sample, z["optical_pose"][i])
        self.history.pop(now - self.ns * self.delay, None)
        if now + self.ns >= self.latest + HORIZON_NS:
            raise ControlError("Optical support for balance expired")
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_subtreeVel(m, d)
        self.index = i
        return d


def states(count, m):
    return dict(
        observed_qpos=np.empty((count, m.nq)),
        observed_qvel=np.empty((count, m.nv)),
        observed_com=np.empty((count, 3)),
        observed_velocity=np.empty((count, 3)),
        latest_optical_ns=np.empty(count, dtype=np.int64),
    )


def record(z, i, observer):
    d = observer.d
    z["observed_qpos"][i] = d.qpos
    z["observed_qvel"][i] = d.qvel
    z["observed_com"][i] = d.subtree_com[1]
    z["observed_velocity"][i] = d.subtree_linvel[1]
    z["latest_optical_ns"][i] = observer.latest


class BalanceSensors:
    """The platform delivers raw samples. The skill sees its own kinematic state."""

    def __init__(self, m, calibration, count, seed, blackout, state):
        self.ports = Transducers(m, calibration, count, seed, blackout)
        self.observer = BaseObserver(m, state, calibration)
        self.estimates = states(count, m)

    def sample(self, i, now, channels, load):
        self.ports.capture(i, now, channels, load)
        data = self.ports.log
        d = self.observer.advance(i, data)
        record(self.estimates, i, self.observer)
        first = min(self.observer.latest, max(0, int(data["interval_start_ns"][i])))
        camera = int(data["optical_ns"][i])
        used = camera >= 0
        accel = data["acceleration_m_s2"][i]
        extras = (accel, [int(used), (now - self.observer.latest) // 1000])
        note = dict(
            acceleration_m_s2=accel.tolist() if i else None,
            optical_sample_ns=str(camera) if used else None,
            optical_arrived_ns=str(now) if used else None,
            optical_pose=data["optical_pose"][i].tolist() if used else None,
            optical_age_ns=str(now - self.observer.latest),
        )
        return d, self.observer.pressure, first, extras, note


def reconstruct(request, readings, *, consume=None):
    """Replay the estimator without a simulated trajectory, controller or stimulus."""
    from ..ms_carrier import CASES

    state = request["state"]
    cfg = request["options"]["sensors"]
    model_name = state["vehicle"]
    if cfg["tick_ns"] not in (125000, 250000, 500000) or cfg["gains"] != FUSION_GAINS:
        raise ValueError("Different balance observer")
    m = instrumented_vehicle(CASES.get(model_name, model_name), cfg["tick_ns"] / NS)
    calibration = Calibration.parse(cfg["calibration"])
    observer = BaseObserver(m, state, calibration)
    count = round(request["goal"]["duration_s"] * NS / observer.ns) + 1
    if cfg["horizon_ns"] != HORIZON_NS:
        raise ValueError("Different balance observation horizon")
    if set(readings) != set(allocate(0, m.nu)):
        raise ValueError("Unexpected balance sensor channels")
    # Materialize zip-backed arrays once before the sequential replay.
    readings = dict(readings)
    for k, sample in allocate(0, m.nu).items():
        data = readings[k]
        if data.shape != (count, *sample.shape[1:]) or data.dtype != sample.dtype:
            raise ValueError("Invalid balance sensor grid")
    result = states(count, m)
    for i in range(count):
        observer.advance(i, readings)
        record(result, i, observer)
        if consume is not None:
            consume(i, observer)
    return result
