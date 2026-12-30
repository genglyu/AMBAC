"""Exchange some locked hull inertia for three ideal independent rotors.

This is an inertially matched simulation fixture, not a model of packaged hardware.
"""

import xml.etree.ElementTree as ET
from copy import copy
from dataclasses import dataclass, replace

import mujoco as mj
import numpy as np

from ...flight import PERIOD

# An identical 18 s budget for both members of every pair.
HALF = [4, 10, 20, 36, 55, 25, 25, 25, 25]
TICKS = np.array(HALF + HALF[::-1])
HORIZON = round(float(TICKS.sum() * PERIOD), 8)
RATED = 0.35
GENEROUS = 2.4


def numbers(x):
    return " ".join(f"{a:.17g}" for a in x)


def momentum(model, q):
    d = mj.MjData(model)
    d.qpos[7:] = q
    mj.mj_fwdPosition(model, d)
    matrix = np.zeros((3, model.nv))
    mj.mj_angmomMat(model, d, matrix, 1)
    return d.subtree_com[1].copy(), matrix[:, 3:]


@dataclass(frozen=True)
class Assembly:
    request: object
    check: object
    original: object
    rig: object
    fraction: float
    inertia: float
    scale: np.ndarray
    window: int

    @property
    def name(self):
        return self.rig.key

    @property
    def start(self):
        return self.check.x.q

    @property
    def n(self):
        return self.original.m.nu

    @property
    def ids(self):
        return np.flatnonzero(self.rig.usable)

    def settings(self):
        return dict(
            rotor_inertia_kgm2=self.inertia,
            rotor_mass_kg=float(self.rig.m.body_mass[-1]),
            reference_Nms=self.scale.tolist(),
            capacity_Nms=(self.fraction * self.scale).tolist(),
            motor_cap_Nm=self.rig.effort[-3:].tolist(),
            limb_start_tick=int(TICKS[: self.window].sum()),
            total_mass_kg=self.rig.mass,
        )


def assemble(case, fraction=RATED):
    """Retain the exact locked mass, center and tensor for every comparison."""
    if fraction not in (0.0, RATED, GENEROUS):
        raise ValueError("Unregistered capacity")
    req, check, craft = case
    m = craft.rig.m
    state = check.x
    if np.any(state.vel) or state.R.magnitude() > 1e-9:
        raise ValueError("Start at rest with identity attitude")
    p, M = momentum(m, state.q)
    scale = np.linalg.norm(M[:, :3], axis=1) * (np.pi / 6) / HORIZON
    J = 0.01 * min(m.body_inertia[1])
    mass = 0.02 * m.body_mass[1]
    remaining = m.body_inertia[1] - 3 * J
    if min(remaining) <= 0 or min(remaining.sum() - 2 * remaining) <= 0:
        raise ValueError("Inadmissible residual inertia")
    # Even a locked rotor must withstand the reaction torque from the hull.
    cap = max(RATED, fraction) * scale
    effort = cap / 3.0
    tree = ET.fromstring(req.craft.plant.xml)
    hull = tree.find("worldbody/body")
    fixed = hull.find("inertial")
    offset = fixed.get("pos")
    fixed.attrib.pop("fullinertia")
    fixed.attrib.update(
        diaginertia=numbers(remaining),
        quat=numbers(m.body_iquat[1]),
        mass=str(m.body_mass[1] - 3 * mass),
    )
    for i in range(3):
        name = f"wheel_{i}"
        shell = ET.SubElement(hull, "body", name=name, pos=offset)
        ET.SubElement(shell, "inertial", mass=str(mass), pos="0 0 0", diaginertia=numbers([J] * 3))
        ET.SubElement(
            shell, "joint", name=name, type="hinge", limited="false", axis=numbers(np.eye(3)[i])
        )
        ET.SubElement(
            tree.find("actuator"),
            "motor",
            joint=name,
            name=name,
            ctrllimited="true",
            ctrlrange=numbers([-effort[i], effort[i]]),
        )
    r = copy(craft.rig)
    r.m = mj.MjModel.from_xml_string(ET.tostring(tree, encoding="unicode"))
    r.d = mj.MjData(r.m)
    r.M = np.zeros((r.m.nv, r.m.nv))
    # No physical limit on rotor phase. This large sentinel only feeds a diagnostic.
    r.range = np.column_stack((r.range, np.tile([[-1e6], [1e6]], (1, 3))))
    r.speed = np.r_[r.speed, cap / J]
    r.effort = np.r_[r.effort, effort]
    r.rest = np.r_[r.rest, np.zeros(3)]
    r.passive = np.r_[r.passive, np.zeros(3, bool)]
    r.ancestor = np.vstack((r.ancestor, np.zeros((3, r.ng))))
    s = replace(state, pos=np.r_[state.pos, np.zeros(3)], vel=np.r_[state.vel, np.zeros(3)])
    c, A = momentum(r.m, s.q)
    if (
        not np.allclose(A[:, :-3], M, rtol=1e-11, atol=1e-8)
        or not np.allclose(A[:, -3:], J * np.eye(3), rtol=1e-11, atol=1e-8)
        or np.linalg.norm(c - p) > 1.0e-10
        or abs(r.m.body_mass.sum() - r.mass) > 1.0e-8
        or not np.array_equal(m.site_bodyid, r.m.site_bodyid)
        or r.m.nu != m.nu + 3
    ):
        raise ValueError("Locked inertia, mass, center or port ordering changed")
    # On the bipeds, several ports ride the limbs. Move only with all
    # valves off, keeping the nozzle wrench map identical for both groups.
    window = 5 if np.any(r.bodies[r.usable] != 1) else 0
    return Assembly(req, replace(check, x=s), craft.rig, r, float(fraction), float(J), scale, window)
