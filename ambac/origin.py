"""Parametric inertial analogue of the RX-78-02 (THE ORIGIN) layout.

Only the reference height, equipment configuration and approximate proportions
come from drawings. Every mass partition and nozzle rating is a hypothesis.
The assembly is a set of inertial solids and clearance envelopes. No artwork
or meshes are needed. +X forward, +Y port, +Z up, hip midpoint at the origin.
"""

from dataclasses import dataclass
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from .dynamics import XML
from .spatial import Connection

ARMATURE = 25.0  # kg m² per balanced joint drive, engineering assumption
HEIGHT = 18.0
HIP = 10.45
SHOULDER = 15.25
ELBOW = 12.75
GRIP = 9.4
KNEE = 6.95
ANKLE = 1.60
GENERATOR = 1_380_000.0  # RX-78-2 comparison only, W
ARM = SHOULDER - ELBOW
THIGH = HIP - KNEE
SHIN = KNEE - ANKLE
WIDTH = 2.97
HALF_HIP = 1.24
PACK_X = -2.53
PACK_Z = 13.15 - HIP
CALF_X = -1.14
CALF_Z = 4.70 - KNEE
MAIN = ("main_l", "main_r")
CALF = ("calf_l", "calf_r")
SITES = MAIN + CALF


@dataclass(frozen=True)
class Layout:
    """Mass is in kg. Equipment is budgeted out of 'gross', never added twice."""

    stage: str = "early"
    carry: str = "arm"  # arm, back, core (inertial control), none
    gross: float = 60000.0
    shield: float = 3000.0
    tool: float = 1500.0
    shoulder: float = 1400.0
    forearm: float = 450.0
    chest: float = 250.0
    pack: float = 3800.0  # extra stores in backpack, above bare assembly
    leg_share: float = 0.35  # fraction of remaining stores on shins
    limb_scale: float = 1.0  # redistribute the bare structure at fixed bare mass
    uniform_scale: float = 1.0  # pure scaling experiment incl. payload
    pods: str = "back-calf"

    def __post_init__(self):
        if self.stage not in ("early", "middle") or self.carry not in ("arm", "back", "core", "none"):
            raise ValueError("Unknown configuration")
        if self.pods not in ("back-calf", "wrist-ankle"):
            raise ValueError("Unknown RCS layout")
        params = (
            self.gross,
            self.shield,
            self.tool,
            self.shoulder,
            self.forearm,
            self.chest,
            self.pack,
            self.leg_share,
            self.limb_scale,
            self.uniform_scale,
        )
        if not np.isfinite(params).all() or min(params) < 0 or self.uniform_scale <= 0:
            raise ValueError("Invalid mass, fraction or scale")
        if not 0 < self.limb_scale <= 1.5 or self.leg_share > 1 or self.balance < 0:
            raise ValueError("Impossible mass balance")

    @property
    def early(self):
        return self.stage == "early"

    @property
    def balance(self):
        held = self.shield + self.tool if self.carry != "none" else 0.0
        fittings = self.shoulder + self.forearm + self.chest if self.early else 0.0
        return self.gross - 43400.0 - self.pack - held - fittings

    @classmethod
    def bare(cls):
        return cls(stage="middle", carry="none", gross=43400.0, pack=0.0)


def num(a):
    return " ".join(f"{x:.14g}" for x in a)


def parts(layout):
    """Uniform boxes (full dimensions in m). Inertias include parallel axes."""
    blocks = []

    def block(link, label, mass, pos, dims):
        if mass > 0:
            blocks.append(
                dict(
                    link=link,
                    label=label,
                    kg=mass * layout.uniform_scale,
                    center_m=pos,
                    dimensions_m=dims,
                )
            )

    # Shared mechanical core = 43.4 t. Move 24.2 t times 'limb_scale'
    # onto the links. Keep the total constant by varying hull mass.
    s = layout.limb_scale
    trunk = "trunk"
    block(trunk, "core", 12200 + 24200 * (1 - s), (0, 0, 3.15), (2.8, 3.9, 4.9))
    block(trunk, "pelvis", 3450, (0, 0, 0.55), (2.9, 4.1, 2.05))
    block(trunk, "upper", 1050, (0, 0, 6.55), (1.65, 1.75, 2.0))
    block(trunk, "backpack", 2500 + layout.pack, (-2.05, 0, 3.93), (1.35, 3.5, 3.15))
    rest = layout.balance
    block(trunk, "hull_stores", rest * (1 - layout.leg_share), (-0.32, 0, 1.10), (2.25, 3.1, 3.6))
    for tag in ("l", "r"):
        block("arm_" + tag, "proximal_arm", 1550 * s, (0, 0, -1.21), (1.24, 1.30, 2.5))
        block("forearm_" + tag, "distal_arm", 2150 * s, (0, 0, -1.97), (1.27, 1.25, 3.75))
        block("leg_" + tag, "thigh", 3600 * s, (0, 0, -1.68), (1.50, 1.55, 3.5))
        block(
            "shin_" + tag,
            "shank",
            3700 * s + rest * layout.leg_share / 2,
            (-0.12, 0, -2.58),
            (1.9, 1.7, 5.3),
        )
        block("shin_" + tag, "foot", 1100 * s, (0.82, 0, -6.07), (3.95, 2.03, 1.76))
    if layout.early:
        block(trunk, "shoulder_unit", layout.shoulder, (-2.0, 1.22, 6.05), (0.79, 0.69, 5.2))
        block(trunk, "chest_unit", layout.chest, (0.68, 1.29, 4.72), (0.9, 0.7, 0.69))
        block("forearm_l", "forearm_unit", layout.forearm, (0.48, 0.12, -2.0), (0.4, 0.84, 2.55))
    if layout.carry in ("arm", "back"):
        if layout.carry == "arm":
            block("forearm_l", "shield", layout.shield, (0.0, 1.31, -1.95), (4.05, 0.4, 10.5))
        else:
            block(trunk, "shield", layout.shield, (-3.21, 0, 2.8), (0.4, 4.05, 10.5))
        block("forearm_r", "hand_load", layout.tool, (0.89, -0.28, -4.52), (0.65, 0.60, 7.40))
    elif layout.carry == "core":
        block(trunk, "ballast", layout.shield + layout.tool, (0, 0, 1.45), (2.25, 2.8, 2.5))
    if not np.isclose(sum(b["kg"] for b in blocks), layout.gross * layout.uniform_scale):
        raise ValueError("Invalid mass bookkeeping")
    return blocks


def combine(blocks):
    w = np.array([b["kg"] for b in blocks])
    xyz = np.array([b["center_m"] for b in blocks])
    dims = np.array([b["dimensions_m"] for b in blocks])
    center = np.average(xyz, axis=0, weights=w)
    # Unnormalized second moment about the new COM.
    offset = xyz - center
    second = (offset.T * w) @ offset + np.diag(w @ dims**2 / 12)
    return w.sum(), center, np.eye(3) * np.trace(second) - second


def xml(layout=Layout()):
    """Generate stand-alone MJCF, with a translated inertia for each payload."""
    tree = ET.parse(XML.with_name("articulated.xml"))
    root = tree.getroot()
    root.set("model", "O-12 free flyer, " + layout.stage + " / " + layout.carry)
    bodies = {body.get("name"): body for body in root.findall(".//body")}
    blocks = parts(layout)
    for name, body in bodies.items():
        for child in list(body):
            if child.tag in ("geom", "site", "inertial"):
                body.remove(child)
        mass, center, inertia = combine([b for b in blocks if b["link"] == name])
        values = inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]
        ET.SubElement(body, "inertial", mass=str(mass), pos=num(center), fullinertia=num(values))

    def geom(body, label, pos, dims, material="white", **kw):
        ET.SubElement(
            body,
            "geom",
            name=label,
            pos=num(pos),
            size=num(np.asarray(dims) / 2),
            material=material,
            **kw,
        )

    def rod(body, label, z1, z2, radius):
        ET.SubElement(
            body,
            "geom",
            type="capsule",
            name=label,
            fromto=num([0, 0, -z1, 0, 0, -z2]),
            size=str(radius),
        )

    def site(body, name, xyz, axis=(0, 0, 1)):
        ET.SubElement(body, "site", name=name, pos=num(xyz), zaxis=num(axis))

    def pod(body, name, xyz):
        if layout.pods == "back-calf":
            site(body, "rcs_" + name, xyz)

    base = bodies["trunk"]
    # Deliberately simple envelopes. Hip/shoulder mounting balls can intersect
    # their parent sockets. Every other cross-link pair enters the gap test.
    geom(base, "bus", (0, 0, 3.45), (2.71, 3.77, 4.22))
    geom(base, "waist", (0, 0, 0.96), (2.46, 3.78, 1.84), "black")
    geom(base, "upper", (0, 0, 6.47), (1.70, 1.78, 2.16), "grey")
    geom(base, "pack", (-2.03, 0, 3.93), (1.45, 3.54, 3.14), "grey")
    for side, sign in (("l", 1), ("r", -1)):
        a, b, c, d = [bodies[p + "_" + side] for p in ("arm", "forearm", "leg", "shin")]
        a.set("pos", num([0, WIDTH * sign, SHOULDER - HIP]))
        b.set("pos", num([0, 0, -ARM]))
        c.set("pos", num([0, HALF_HIP * sign, 0]))
        d.set("pos", num([0, 0, -THIGH]))

        def geo_id(name, side=side):
            return name + "_" + side

        for link, name, radius in [(a, "shoulder", 0.68), (c, "hip", 0.71)]:
            geom(link, geo_id(name), (0, 0, 0), [2 * radius], "grey", type="sphere", group="2")
        rod(a, geo_id("humerus"), 0.85, 1.28, 0.51)
        geom(a, geo_id("elbow"), (0, 0, -ARM), [0.96], "black", type="sphere")
        rod(b, geo_id("fore"), 1.28, 2.62, 0.59)
        geom(b, geo_id("end_effector"), (0, 0, GRIP - ELBOW), (1.01, 1.07, 1.05), "black")
        rod(c, geo_id("femur"), 1.21, 2.18, 0.63)
        geom(c, geo_id("knee"), (0, 0, -THIGH), [1.22], "black", type="sphere")
        rod(d, geo_id("lower"), 1.62, 4.81, 0.81)
        geom(d, geo_id("sole"), (0.80, 0, -KNEE + 0.67), (3.91, 2.01, 1.34), "grey")
        site(b, "wrist_" + side, (0, 0, GRIP - ELBOW))
        site(d, "ankle_" + side, (0, 0, -SHIN))
        xyz = (PACK_X, sign * 0.86, PACK_Z)
        calf = (CALF_X, 0, CALF_Z)
        site(base, "main_" + side, xyz, (0.5, 0, np.sqrt(0.75)))
        site(d, "calf_" + side, calf, (1, 0, 0))
        pod(base, "back_" + side, xyz)
        pod(d, "calf_" + side, calf)
    for block in blocks:
        if block["label"] in ("shield", "hand_load", "shoulder_unit", "chest_unit", "forearm_unit"):
            geom(
                bodies[block["link"]], block["label"], block["center_m"], block["dimensions_m"], "orange"
            )
    ET.indent(tree)
    return ET.tostring(root, encoding="unicode") + "\n"


def vehicle(layout=Layout()):
    return mj.MjModel.from_xml_string(xml(layout))


def static(m):
    """Straight, at rest. Locked inertia is about system COM in trunk axes."""
    c = Connection(m)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    i = c.initial
    return dict(
        mass_kg=float(c.mass),
        com_m=d.subtree_com[1].tolist(),
        I_kg_m2=i.tolist(),
        principal_kg_m2=np.linalg.eigvalsh(i).tolist(),
        moving_mass_kg=float(c.mass - m.body_mass[1]),
    )


# Independent engineering scenario. These are design variables, neither
# measurements of a kit's travel nor canonical joint specifications.
RANGE_DEG = np.array(
    [
        [-150, 110],
        [-10, 120],
        [-110, 110],
        [0, 150],
    ]
    * 2
    + [
        [-125, 70],
        [-8, 85],
        [-78, 78],
        [0, 145],
    ]
    * 2,
    dtype=float,
)
READY_DEG = np.array([-8, 18, 0, 38, -8, 18, 0, 38, -15, 10, 0, 30, -15, 10, 0, 30], float)
READY = np.deg2rad(READY_DEG)
LIFT = np.array([0, 1, 3, 4, 5, 7, 8, 9, 11, 12, 13, 15])


def dexterous_xml(layout=Layout(), *, armature=ARMATURE):
    """Four three-axis proximal joints plus four independent flexors."""
    root = ET.fromstring(xml(layout))
    root.set("model", "O-16 orbital manipulator, " + layout.stage + " / " + layout.carry)
    if not np.isfinite(armature) or armature < 0:
        raise ValueError("Invalid equivalent rotor inertia")
    # Balanced counter-rotors add energy proportional to relative joint speed
    # squared. They keep co-located pitch/twist drive coordinates independent
    # in the mass matrix even when the two physical axes align at 90 degrees.
    root.find("./default/joint").set("armature", str(armature))
    motors = root.find("actuator")
    motors.clear()
    for side, sign in (("l", 1), ("r", -1)):
        for link, joint in (("arm", "shoulder"), ("leg", "hip")):
            b = root.find(f".//body[@name='{link}_{side}']")
            j = ET.Element("joint", name=f"{joint}_twist_{side}", axis=f"0 0 {sign}")
            b.insert(list(b).index(b.findall("joint")[-1]) + 1, j)
    joints = root.findall("./worldbody//joint")
    for joint, bounds in zip(joints, RANGE_DEG, strict=True):
        joint.set("range", num(bounds))
        name = joint.get("name")
        ET.SubElement(motors, "motor", name=name, joint=name)
    # Slender shafts end before the hinge. Keep heavy boxes for the inertia
    # and check the deployed covers, shield and payload for actual interference.
    for g in root.findall(".//body/geom"):
        name = g.get("name")
        if name.startswith("humerus_"):
            g.set("fromto", "0 0 -0.79 0 0 -1.08")
            g.set("size", "0.43")
        if name.startswith("fore_"):
            g.set("fromto", "0 0 -1.42 0 0 -2.62")
            g.set("size", "0.54")
        if name.startswith("femur_"):
            g.set("fromto", "0 0 -1.22 0 0 -1.88")
            g.set("size", "0.53")
        if name.startswith("lower_"):
            g.set("fromto", "0 0 -1.74 0 0 -4.81")
            g.set("size", "0.75")
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"


def dexterous(layout=Layout(), *, armature=ARMATURE):
    m = mj.MjModel.from_xml_string(dexterous_xml(layout, armature=armature))
    if m.nu != 16 or any(m.joint(i + 1).name != m.actuator(i).name for i in range(16)):
        raise RuntimeError("Unexpected actuator order")
    return m
