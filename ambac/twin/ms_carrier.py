"""Measured hand and shield sockets for the same 20-hinge ground vehicle."""

import json
from dataclasses import dataclass
from functools import lru_cache
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .common import G0
from .fleet import LOADOUTS
from .ms_cargo import MASS, equipment, proxies
from .ms_gravity import model
from .ms_inputs import UNPACKED
from .ms_shield import REGISTRATION
from .surface import xml


@dataclass(frozen=True)
class Carrier:
    key: str
    item: str
    shield_kg: float = 0.0
    hand_kg: float = MASS

    @property
    def shoulder(self):
        return self.item == "launcher"

    @property
    def name(self):
        return self.key + "-" + self.item

    @property
    def neutral(self):
        if self.shoulder:
            return [99, 23, -12, 59] if self.key == "rx78" else [93, 23, -11, 51]
        return [44, 24, -11, 70] if self.key == "rx78" else [44, 24, -11, 78]

    @property
    def tilt(self):
        return 40 if self.name == "rx78-launcher" else 0

    def plant(self, dt):
        return mj.MjModel.from_xml_string(xml(G0, 0.7, dt, source=loaded(self)[0]))


CASES = {
    c.name: c
    for k in ("rx78", "zaku")
    for c in [Carrier(k, LOADOUTS[k]["order"][0], LOADOUTS[k]["mass_overrides_kg"].get("shield", 0.0))]
}


def orientation(angles):
    b, c, d, e = angles
    return Rotation.from_euler("YXZ", [-b, -c, -d], degrees=True) * Rotation.from_euler(
        "y", -e, degrees=True
    )


def vector(a):
    return " ".join(format(x, ".15g") for x in a)


def attach(root, link, parts):
    """Mass and principal moments of rigid boxes in forearm coordinates."""
    body = root.find(f".//body[@name='{link}']")
    inertial = body.find("inertial")
    mass = float(inertial.get("mass"))
    center = np.fromstring(inertial.get("pos"), sep=" ")
    x, y, z, xy, xz, yz = np.fromstring(inertial.get("fullinertia"), sep=" ")
    inertia = np.array([[x, xy, xz], [xy, y, yz], [xz, yz, z]])

    def parallel(v):
        return v @ v * np.eye(3) - np.outer(v, v)

    for name, dm, p, r, size in parts:
        size = np.asarray(size)
        inertia += dm * (
            mass / (mass + dm) * parallel(p - center) + r @ np.diag((size @ size - size**2) / 12) @ r.T
        )
        center = (mass * center + dm * p) / (mass + dm)
        mass += dm
        ET.SubElement(
            body,
            "geom",
            name=name,
            type="box",
            pos=vector(p),
            size=vector(size / 2),
            quat=vector(Rotation.from_matrix(r).as_quat(scalar_first=True)),
        )
    inertial.set("mass", str(mass))
    inertial.set("pos", vector(center))
    inertial.set("fullinertia", vector(inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]))


@lru_cache
def loaded(case):
    reg, items = equipment(UNPACKED, case.key)
    piece = items[case.item]
    # The original mounts are for stowage / free flight. Lock the grip
    # with the bore horizontal at a representative 20-degree trunk lean.
    frame = (Rotation.from_euler("y", 20, degrees=True) * orientation(case.neutral)).inv()
    frame = frame * Rotation.from_euler("x", case.tilt, degrees=True)
    roll = (frame * Rotation.from_euler("y", -90, degrees=True)).as_euler("ZXY", degrees=True)[0]
    w = np.array(reg["wrist_m"])
    flex = {"rx78-launcher": 15, "zaku-rifle": -22}.get(case.name, 0)
    wrist = Rotation.from_euler("ZY", [roll, flex], degrees=True)
    anchor = w + wrist.apply(reg["anchor_m"] - w)
    R = frame.as_matrix()
    # Section the *unrotated* solid. Preserve the same inertial model
    # when the wrist rotates, instead of reboxing a tilted barrel.
    piece.meta.update(axis=np.eye(3), held_m=np.zeros(3))
    boxes = proxies(piece, case.hand_kg)
    parts = [
        ("hand_" + str(i), b["mass"], anchor + R @ b["center"], R, b["size"])
        for i, b in enumerate(boxes)
    ]
    root = ET.fromstring(model(case.key)[1])
    attach(root, "fore_r", parts)
    spec = dict(
        item=case.item,
        axis=R.tolist(),
        held_m=anchor.tolist(),
        wrist_deg=roll,
        wrist_rotation=wrist.as_matrix().tolist(),
        mass_kg=case.hand_kg,
        shield_kg=case.shield_kg,
    )
    if case.shoulder:
        # A telescoping support from the moving shoulder plate to the tube.
        # A MuJoCo spatial tendon with a dead zone transmits compression only.
        pad = np.array([0.95, -0.70, -0.55] if case.key == "rx78" else [1.04, -1.10, -0.50])
        band = anchor + R @ [-4.45, 0, 1.42 if case.key == "rx78" else 1.33]
        for name, link, point in (("pad", "upper_r", pad), ("band", "fore_r", band)):
            ET.SubElement(root.find(f".//body[@name='{link}']"), "site", name=name, pos=vector(point))
        lever = np.fromstring(root.find(".//body[@name='fore_r']").get("pos"), sep=" ")
        nominal = lever + Rotation.from_euler("y", -case.neutral[3], degrees=True).apply(band)
        rest = np.linalg.norm(nominal - pad) + 0.10
        stiffness = 80000.0
        support = ET.SubElement(
            ET.SubElement(root, "tendon"),
            "spatial",
            name="shoulder_brace",
            stiffness=str(stiffness),
            springlength=vector([rest, 50.0]),
        )
        for site in ("pad", "band"):
            ET.SubElement(support, "site", site=site)
        spec["brace"] = dict(pad=pad.tolist(), band=band.tolist(), rest_m=rest, k_N_m=stiffness)
    if case.shield_kg:
        if case.key != "rx78":
            raise ValueError("Only the RX has this forearm latch")
        shield = json.loads(REGISTRATION.read_text())
        attach(
            root,
            "fore_l",
            [("plate", case.shield_kg, np.array(shield["center_m"]), np.eye(3), shield["size_m"])],
        )
        spec["plate"] = shield["center_m"]
    return ET.tostring(root, encoding="unicode"), spec
