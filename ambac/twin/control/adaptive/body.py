"""Analytical payload fixtures, separate motor observations and MuJoCo plants."""

from copy import copy, deepcopy
from dataclasses import dataclass
from functools import lru_cache
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from ...condition import assemble, checked, number
from ..model import vector
from ..packet import frozen

PERIOD = 0.04
STEP = 0.005
RADIUS = 0.25
MAX_MASS = 20_000.0
MAX_SHIFT_M = 0.2


def xyz(value):
    return " ".join(f"{x:.17g}" for x in value)


@dataclass(frozen=True)
class Fixture:
    """A possible interaction model. Its mode and coefficients are inferred."""

    kind: str = "free"
    mount: str = ""
    offset_m: tuple = ()
    length_m: float = 0.0
    stiffness_N_m: float = 0.0
    damping_Ns_m: float = 0.0

    @property
    def contact(self):
        return self.kind in ("cable", "push")


def tool(craft):
    """The calibrated right terminal marker, independent of any external object."""
    return tuple((2 * craft.plant.model.body("fore_r").ipos).tolist())


@dataclass(frozen=True)
class Sample:
    q: np.ndarray
    v: np.ndarray
    t: float

    @classmethod
    def read(cls, d):
        return cls(frozen(d.qpos, d.qpos.shape), frozen(d.qvel, d.qvel.shape), float(d.time))


def payload_xml(craft, fixture, mass, damage, step):
    """Isotropic rigid ballast or a separate free mass with a unilateral spring."""
    root = ET.fromstring(craft.plant.xml)
    root.find("option").set("timestep", str(step))
    world = root.find("worldbody")
    root_body = world.find("body")
    ET.SubElement(root_body, "site", name="base_imu", pos="0 0 0")
    sensor = ET.SubElement(root, "sensor")
    ET.SubElement(sensor, "accelerometer", name="inertial", site="base_imu")
    if damage:
        body, fraction = damage
        link = next((b for b in world.iter("body") if b.get("name") == body), None)
        if link is None or link.find("inertial") is None:
            raise ValueError("Damaged body is not present")
        inertial = link.find("inertial")
        for field in ("mass", "fullinertia", "diaginertia"):
            if field in inertial.attrib:
                inertial.set(field, xyz((1.0 - fraction) * np.fromstring(inertial.get(field), sep=" ")))
    if fixture.kind != "free":
        link = next((b for b in world.iter("body") if b.get("name") == fixture.mount), None)
        if link is None:
            raise ValueError("Attachment point missing from the surveyed body")
        if fixture.contact:
            ET.SubElement(link, "site", name="line_origin", pos=xyz(fixture.offset_m))
            load = ET.SubElement(world, "body", name="cargo")
            ET.SubElement(load, "freejoint", name="cargo_free")
            ET.SubElement(load, "site", name="line_end", pos="0 0 0")
            tendon = ET.SubElement(root, "tendon")
            spring = ET.SubElement(
                tendon,
                "spatial",
                name="tow",
                stiffness=str(fixture.stiffness_N_m),
                springlength=(
                    f"0 {fixture.length_m}" if fixture.kind == "cable" else f"{fixture.length_m} 1000"
                ),
            )
            if fixture.damping_Ns_m:
                spring.set("damping", str(fixture.damping_Ns_m))
            ET.SubElement(spring, "site", site="line_origin")
            ET.SubElement(spring, "site", site="line_end")
        else:
            load = ET.SubElement(link, "body", name="cargo", pos=xyz(fixture.offset_m))
        ET.SubElement(
            load, "inertial", mass=str(mass), pos="0 0 0", diaginertia=xyz([0.4 * mass * RADIUS**2] * 3)
        )
    return ET.tostring(root, encoding="unicode")


class Body:
    """Actual and predicted bodies are different MjModel/MjData objects."""

    def __init__(self, craft, fixture=Fixture(), mass=0.0, *, damage=None, step=STEP):
        if fixture.kind != "free" and not 0 < mass <= MAX_MASS:
            raise ValueError("Missing or unsupported payload inertia")
        self.craft = craft
        self.fixture = fixture
        self.payload = mass
        self.damage = damage
        self.xml = payload_xml(craft, fixture, mass, damage, step)
        self.m = m = mj.MjModel.from_xml_string(self.xml)
        m.opt.timestep = step
        self.d = mj.MjData(m)
        self.n = m.nu
        self.stride = round(PERIOD / step)
        if self.stride < 1 or abs(self.stride * step - PERIOD) > 1e-12:
            raise ValueError("Unaligned adaptive clock")
        if not np.array_equal(m.actuator_trnid[:, 0], np.arange(1, m.nu + 1)):
            raise ValueError("Noncanonical actuator order")
        self.low, self.high = m.jnt_range[1 : 1 + m.nu].T
        self.effort = m.actuator_ctrlrange[:, 1].copy()
        self.speed = np.array([j.speed for j in craft.table])
        self.d.qpos[7 : 7 + self.n] = craft.q
        self.mass = m.body_mass.sum()
        self.M = np.empty((m.nv, m.nv))
        self.names = [m.joint(i + 1).name for i in range(self.n)]
        self.forward()

    def replica(self, *, step):
        """Independent native arrays, no mutable integration state is shared."""
        b = copy(self)
        b.m = copy(self.m)
        b.d = mj.MjData(b.m)
        b.M = np.empty_like(self.M)
        b.low, b.high = b.m.jnt_range[1 : 1 + b.n].T
        b.effort = self.effort.copy()
        b.speed = self.speed.copy()
        b.names = self.names.copy()
        b.stride = round(PERIOD / step)
        if b.stride < 1 or abs(b.stride * step - PERIOD) > 1e-12:
            raise ValueError("Unaligned prediction step")
        b.m.opt.timestep = step
        return b

    def forward(self):
        mj.mj_forward(self.m, self.d)
        mj.mj_subtreeVel(self.m, self.d)

    def reset(self, sample):
        """Only prediction replicas may be initialized from a measurement."""
        self.d.qpos[:] = sample.q
        self.d.qvel[:] = sample.v
        self.d.time = sample.t
        self.d.ctrl.fill(0.0)
        self.forward()

    def load(self, sample):
        """Map a measured state onto this body when solving the mass equations."""
        d = self.d
        d.qpos[:] = sample.q[: self.m.nq]
        d.qvel[:] = sample.v[: self.m.nv]
        mj.mj_fwdPosition(self.m, d)
        mj.mj_fwdVelocity(self.m, d)

    def dynamics(self, sample):
        self.load(sample)
        mj.mj_fullM(self.m, self.d, self.M)
        n = 6 + self.n
        return self.M[:n, :n], (self.d.qfrc_passive - self.d.qfrc_bias)[:n]

    def step(self, tau):
        self.d.ctrl[:] = tau
        mj.mj_step(self.m, self.d, nstep=self.stride)
        if self.d.warning.number.any():
            raise ArithmeticError("MuJoCo integration warning")
        return Sample.read(self.d)

    def momentum(self):
        d = self.d
        self.forward()
        p = self.m.body_mass.sum() * d.subtree_linvel[0]
        x, y, z = d.subtree_com[0]
        a, b, c = p
        h = d.subtree_angmom[0] + np.array([y * c - z * b, z * a - x * c, x * b - y * a])
        return np.r_[p, h]


@lru_cache(maxsize=32)
def _calibration(vehicle, missing):
    """Only compile fixed catalogue branches, without observations or fitted masses."""
    return Body(assemble(vehicle, limbs={name: "missing" for name in missing}))


def calibrated(vehicle, missing=()):
    template = _calibration(vehicle, tuple(missing))
    model = template.replica(step=STEP)
    model.craft = deepcopy(template.craft)
    model.d.qpos[7:] = model.craft.q
    model.forward()
    return model


def scene_body(vehicle, attitude, scene, *, step=STEP):
    """Simulation setup only. No scene data may be passed to the identifier."""
    checked(scene, ("limbs", "attachment", "loss"), "scene")
    limbs = scene.get("limbs", {})
    if not isinstance(limbs, dict) or any(v != "missing" for v in limbs.values()):
        raise ValueError("Expected detached limbs")
    craft = assemble(vehicle, limbs=limbs)
    damage = None
    if loss := scene.get("loss"):
        checked(loss, ("body", "fraction"), "loss")
        damage = (loss.get("body"), number(loss.get("fraction"), "loss.fraction", 0, 0.8))
    data = scene.get("attachment", {})
    if not isinstance(data, dict):
        raise ValueError("Expected an attachment description")
    fixture = Fixture()
    mass = 0.0
    if data:
        kind = data.get("kind")
        fields = ["kind", "mass_kg"]
        if kind == "rigid":
            fields.append("offset_m")
        elif kind in ("cable", "push"):
            fields.extend(
                (
                    "length_m",
                    "stiffness_N_m",
                    "damping_Ns_m",
                    "direction",
                    "extension_m",
                    "speed_m_s",
                    "velocity_m_s",
                )
            )
        else:
            raise ValueError("Expected rigid, cable or push")
        checked(data, fields, "attachment")
        if "fore_r" in craft.absent:
            raise ValueError("The intended contact point has been lost")
        mass = number(data.get("mass_kg"), "mass_kg", 1, MAX_MASS)
        offset = vector(data.get("offset_m", tool(craft)), 3, "offset_m")
        if np.linalg.norm(offset) > 10:
            raise ValueError("Fixture offset outside the model")
        fixture = Fixture(
            kind,
            "fore_r",
            tuple(offset.tolist()),
            number(data.get("length_m", 3.0), "length_m", 1, 50) if kind != "rigid" else 0.0,
            number(data.get("stiffness_N_m", 3000.0), "stiffness_N_m", 10, 100_000)
            if kind != "rigid"
            else 0.0,
            number(data.get("damping_Ns_m", 0.0), "damping_Ns_m", 0, 10000),
        )
    plant = Body(craft, fixture, mass, step=step, damage=damage)
    d = plant.d
    d.qpos[3:7] = attitude.as_quat(scalar_first=True)
    plant.forward()
    if fixture.contact:
        direction = vector(data.get("direction", [-1, 0, 0]), 3, "direction")
        if np.linalg.norm(direction) < 1e-8:
            raise ValueError("Expected an observed object direction")
        direction = direction / np.linalg.norm(direction)
        sign = 1 if fixture.kind == "cable" else -1
        length = fixture.length_m + number(data.get("extension_m", sign * 0.35), "extension_m", -2, 2)
        if length < 0.1:
            raise ValueError("Object coincides with its contact marker")
        d.qpos[-7:-4] = d.site("line_origin").xpos + length * direction
        if "velocity_m_s" in data:
            if "speed_m_s" in data:
                raise ValueError("Use either a radial speed or a world velocity")
            velocity = vector(data["velocity_m_s"], 3, "velocity_m_s")
            if np.linalg.norm(velocity) > 5.0:
                raise ValueError("Object velocity outside the simulation envelope")
            d.qvel[-6:-3] = velocity
        else:
            d.qvel[-6:-3] = number(data.get("speed_m_s", sign * 0.35), "speed_m_s", -5, 5) * direction
        plant.forward()
    return plant
