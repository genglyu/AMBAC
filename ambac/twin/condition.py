"""Measured joint state and the as-flown multibody model.

A failed part stays at its measured angle when latched. A missing part removes
the whole descendant subtree including all its nozzles. Both operations are
applied before computing the mass matrix or allocating thrust. The incoming
snapshot always describes the surviving craft after the event.
"""

import json
from copy import copy
from dataclasses import dataclass, replace
from functools import lru_cache
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .build import num
from .clearance import audit
from .common import D2R, articulated
from .design import NAMES, Design
from .effort import Vehicle
from .envelope import safe_limits
from .installed import LAYOUT, published
from .ms_model import FOLDER as MS_FOLDER
from .ms_model import PLATE_PROFILES, calibrated_design
from .ms_model import SURVEYED as MS_PROFILES

PROFILES = {
    key if mode == "nominal" else f"{key}_{mode}": (key, mode)
    for key, modes in NAMES.items()
    for mode in modes
}
STATES = ("active", "locked", "missing", "passive")
AVAILABLE = {
    **PROFILES,
    **MS_PROFILES,
    **{key + "_nominal": (key, "nominal") for key in LAYOUT},
    **{key: (key, "installed") for key in LAYOUT},
}


def number(x, name, lo=-np.inf, hi=np.inf):
    if isinstance(x, (bool, np.bool_)) or not isinstance(x, (float, int, np.integer, np.floating)):
        raise ValueError(f"{name}: expected a number")
    if not np.isfinite(x) or not lo <= x <= hi:
        raise ValueError(f"{name}: expected a finite number in [{lo}, {hi}]")
    return float(x)


def checked(obj, choices, label):
    if not isinstance(obj, dict):
        raise ValueError(f"{label}: expected an object")
    unknown = set(obj) - set(choices)
    if unknown:
        raise ValueError(f"{label}: unknown {sorted(map(str, unknown))}")
    return obj


@lru_cache(maxsize=36)
def template(name):
    if not isinstance(name, str) or name not in AVAILABLE:
        raise ValueError("Unknown profile")
    if name in LAYOUT:
        return published(name)
    with TemporaryDirectory() as dest:
        return calibrated_design(*AVAILABLE[name]).compile(Path(dest))


def loaded_plant(name, hand=None, left_shield_kg=None, loadout=None):
    """Assemble both forearm loads before compiling either topology."""
    if name not in ("rx78", "zaku", "rx78_ms_grille", "zaku_ms_outer", *PLATE_PROFILES):
        raise ValueError("No registered hand solids for this profile")
    key, mode = AVAILABLE[name]
    plant = published(key) if name in LAYOUT else calibrated_design(key, mode)
    if loadout is not None:
        from .outfit import mount

        if name not in LAYOUT or hand is not None:
            raise ValueError("A loadout occupies the right hand on an installed rig")
        mount(plant, loadout)
    if left_shield_kg is not None:
        mass = number(left_shield_kg, "left_shield_kg", 0.0)
        if name == "rx78":
            if not mass:
                raise ValueError("Expected positive attached shield mass")
            plate = json.loads((MS_FOLDER / "gear/rx78/shield.json").read_text())
            plant._add_load("fore_l", [dict(mass=mass, center=plate["center_m"], size=plate["size_m"])])
            plant.data["left_shield_kg"] = mass
        else:
            plant.attach_shield(mass)
    if hand is None:
        return plant
    checked(hand, ("item", "mass_kg"), "right_hand")
    item = hand.get("item")
    mass = number(hand.get("mass_kg"), "right_hand.mass_kg", 0.0)
    reg = json.loads((MS_FOLDER / "gear" / key / "registration.json").read_text())
    if not isinstance(item, str) or item not in reg["items"]:
        raise ValueError("Unknown right-hand item for this vehicle")
    gear = reg["items"][item]
    if not gear["rigid"] or not mass:
        raise ValueError("The right hand needs a rigid item and a positive mass")
    if name == "zaku" and item == "launcher":
        from .outfit import carry_launcher, equipment

        carry_launcher(plant, equipment(key)["items"][item], mass)
    else:
        ratio = mass / reg["load_kg"]
        plant.carry([dict(b, mass=b["mass"] * ratio) for b in gear["boxes"]])
    plant.data["right_hand"] = dict(item=item, mass_kg=mass)
    return plant


def carrying(name, hand, left_shield_kg=None, loadout=None):
    plant = loaded_plant(name, hand, left_shield_kg, loadout)
    with TemporaryDirectory() as dest:
        return plant.compile(Path(dest))


def limb_roots(p):
    arms, legs = ("shoulder_pitch", "hip_pitch")
    if p.name in ("ball", "zeong"):
        arms, legs = "pitch", None
    elif p.name == "oggo":
        arms, legs = "spread", None
    groups = {}
    for side, letter in (("left", "l"), ("right", "r")):
        groups[side + "_arm"] = f"{arms}_{letter}"
        if legs:
            groups[side + "_leg"] = f"{legs}_{letter}"
        if p.name == "oggo":
            groups[side + "_pod"] = "drum_pitch_" + letter
    return groups


def descendants(p, name):
    by_joint = {j.name: j for j in p.joints}
    reached = {by_joint[name].link}
    for j in p.joints:
        if j.parent in reached:
            reached.add(j.link)
    return [j.name for j in p.joints if j.link in reached]


@dataclass
class Craft:
    name: str
    plant: Design
    measured: np.ndarray
    rates: np.ndarray
    mask: list
    ports: list
    latched: set
    absent: set
    table: list
    spec: dict
    joints: dict
    fractions: dict
    contact_law: dict | None = None

    @property
    def right_hand(self):
        return self.spec.get("right_hand")

    @property
    def left_shield_kg(self):
        return self.spec.get("left_shield_kg")

    @property
    def q(self):
        return self.measured[self.mask]

    @property
    def passive(self):
        return np.array([self.joints[j.name]["state"] == "passive" for j in self.table], dtype=bool)

    @property
    def dq(self):
        return self.rates[self.mask]

    def expand(self, q):
        q = np.asarray(q)
        full = np.broadcast_to(self.measured, (*q.shape[:-1], len(self.measured))).copy()
        full[..., self.mask] = q
        return full

    def audit(self, q, enabled, **geometry):
        pose = self.expand(q)
        hits = {}
        if self.name in LAYOUT and (enabled is None or np.any(enabled)):
            from .surfaces import SurfaceGate, available

            if available(self.plant):
                pose = pose.reshape(-1, len(self.plant.joints))
                ports = self.plant.ports
                active = np.broadcast_to(True if enabled is None else enabled, (len(pose), len(ports)))
                hits = SurfaceGate(self).replay(
                    pose, active, geometry.get("steering"), geometry.get("sites")
                )
                # The simplified forearm mass proxy contains no through-hole.
                # The full rectangular-stream check above covers these ports.
                enabled = active & [p.name not in self.spec["hand_vectoring"] for p in ports]
        result = audit(self.plant.name, pose, enabled, prototype=self.plant, **geometry)
        if hits:
            result["passed"] = False
            result["plume"].update(hits)
        return result

    def vehicle(self, variant=None, *, q=None, scan=None, blocked=()):
        if variant is None:
            variant = "native" if self.name in LAYOUT else "rcs"

        def make(off):
            r = Vehicle(
                self.plant.name,
                variant,
                off,
                model=self.plant.model,
                description=self.spec,
                table=self.table,
            )
            r.passive = self.passive
            r.contact_law = self.contact_law
            # The four independently capped valves on each hand cannot
            # borrow from the hull's RCS feed (or from the other forearm).
            hands = self.spec.get("hand_vectoring")
            if hands:
                r.aux &= ~np.isin(r.names, list(hands))
            return r

        off = set(blocked)
        rig = make(sorted(off))
        if q is not None:
            half, _ = safe_limits(rig, q, 0.0)
            off.update(rig.names[i] for i in np.flatnonzero(half < 0))
        if scan is not None:
            result = self.audit(scan, rig.usable)
            if result["body"]:
                raise ArithmeticError(f"Collision {result['body']}")
            off.update(n.split("/")[0] for n in result["plume"])
        if off != set(blocked):
            rig = make(sorted(off))
        return rig

    def info(self, rig, q):
        state = rig.at(q)
        B = rig.M[3:6, 3:] - rig.M[3:6, :3] @ np.linalg.solve(rig.M[:3, :3], rig.M[:3, 3:])
        A = -np.linalg.solve(B[:, :3], B[:, 3:])
        return dict(
            key=self.name,
            **({"loadout": self.spec["loadout"]} if "loadout" in self.spec else {}),
            missing=sorted(self.absent),
            locked=sorted(self.latched),
            mass_kg=float(rig.mass),
            dropped_kg=float(
                max(0, template(self.name).gross + self.spec.get("payload_kg", 0) - rig.mass)
            ),
            **({"right_hand": self.right_hand.copy()} if self.right_hand else {}),
            **({"left_shield_kg": self.left_shield_kg} if self.left_shield_kg else {}),
            initial_com_m=state.c.tolist(),
            inertia=B[:, :3].tolist(),
            coupling=B[:, 3:].tolist(),
            rate_map=A.tolist(),
            rank=int(np.linalg.matrix_rank(A)) if A.size else 0,
            qindex=self.mask,
            pindex=self.ports,
            available_rcs=int((rig.aux & rig.usable).sum()),
            blocked=list(rig.blocked),
            active_joints=int((~self.passive).sum()),
            passive_joints=[j.name for j, free in zip(self.table, self.passive, strict=True) if free],
            joint_names=[j.name for j in self.table],
            port_names=rig.names,
            remaining_main_N=sum(p["limit"] for p in self.spec["ports"] if p["group"] != "rcs"),
        )

    def snapshot(self, q, dq):
        snapshot = {k: v.copy() for k, v in self.joints.items()}
        for j, pos, vel in zip(self.table, q, dq, strict=True):
            snapshot[j.name].update(angle_deg=float(pos / D2R), rate_deg_s=float(vel / D2R))
        state = dict(vehicle=self.name, joints=snapshot, ports=self.fractions.copy())
        if "loadout" in self.spec:
            state["loadout"] = self.spec["loadout"]
        if self.right_hand:
            state["right_hand"] = self.right_hand.copy()
        if self.left_shield_kg:
            state["left_shield_kg"] = self.left_shield_kg
        return state


def assemble(
    name,
    *,
    joints=None,
    limbs=None,
    ports=None,
    right_hand=None,
    left_shield_kg=None,
    loadout=None,
    physical=False,
    emergency=False,
    contact_law=None,
):
    if contact_law is not None and not physical:
        raise ValueError("contact_law requires physical self-contact")
    source = (
        template(name)
        if right_hand is None and left_shield_kg is None and loadout is None
        else carrying(name, right_hand, left_shield_kg, loadout)
    )
    p = copy(source)
    roots = limb_roots(source)
    joint_map = {j.name: j for j in source.joints}
    branch = {}
    for part, status in checked({} if limbs is None else limbs, roots, "limbs").items():
        if status not in STATES:
            raise ValueError(f"limbs.{part}: invalid condition")
        for jname in descendants(source, roots[part]):
            if jname in branch and branch[jname] != status:
                raise ValueError("Conflicting subtree states")
            branch[jname] = status
    inputs = checked({} if joints is None else joints, joint_map, "joints")
    measured = source.q.copy()
    rates = measured * 0
    mask, table = [], []
    absent, latched = set(), set()
    snapshot = {}
    xml = ET.fromstring(source.xml)
    motors = xml.find("actuator")
    hull = xml.find("worldbody/body")
    bodies = {b.get("name"): b for b in hull.iter("body")}
    for i, j in enumerate(source.joints):
        n = j.name
        values = checked(
            inputs.get(n, {}),
            ["angle_deg", "rate_deg_s", "state", "effort_scale", "speed_scale", "damping_Nm_s"],
            n,
        )
        status = values.get("state", branch.get(n, "active"))
        if status not in STATES:
            raise ValueError(f"{n}: invalid state")
        if n in branch and status != branch[n]:
            raise ValueError(f"{n}: conflicting branch condition")
        inherited = j.parent in absent
        if inherited and (n in branch or n in inputs) and status != "missing":
            raise ValueError(f"{n}: parent is missing")
        if inherited or status == "missing":
            if set(values) - {"state"}:
                raise ValueError(f"{n}: missing joint cannot have measurements")
            status = "missing"
            absent.add(j.link)
        node = bodies[j.link]
        hinge = node.find("joint")
        motor = motors.find("motor[@joint='" + n + "']")
        if status in ("locked", "missing"):
            motors.remove(motor)
        if status == "missing":
            if not inherited:
                bodies[j.parent].remove(node)
            snapshot[n] = dict(state=status)
            continue
        scale = number(values.get("effort_scale", 1), n + ".effort_scale", 0, 100)
        speed = number(values.get("speed_scale", 1), n + ".speed_scale", 0, 100)
        allowance = 0.02 / D2R if physical and emergency else 0.0
        a = number(
            values.get("angle_deg", source.pose[i]),
            n + ".angle_deg",
            j.limits[0] - allowance - 1e-10,
            j.limits[1] + allowance + 1e-10,
        )
        w = number(values.get("rate_deg_s", 0), n + ".rate_deg_s")
        damping = number(values.get("damping_Nm_s", 0.0), n + ".damping_Nm_s", 0.0)
        if damping and status != "passive":
            raise ValueError(f"{n}: bearing damping is defined for passive hinges")
        if status == "passive":
            if speed == 0 or values.get("effort_scale", 0) != 0:
                raise ValueError(f"{n}: a passive hinge needs a speed rating and zero effort")
            scale = 0.0
        if status == "active" and min(scale, speed) == 0:
            raise ValueError(f"{n}: zero capacity needs an explicit failure state")
        if not emergency and abs(w) * D2R > j.speed * speed + 1e-9:
            raise ValueError(f"{n}: exceeds joint speed")
        measured[i] = a * D2R
        rates[i] = w * D2R
        snapshot[n] = dict(
            state=status, angle_deg=a, rate_deg_s=w, effort_scale=scale, speed_scale=speed
        )
        if status == "locked":
            if w != 0:
                raise ValueError(f"{n}: latched joint cannot rotate")
            node.set(
                "quat",
                num(Rotation.from_rotvec(np.asarray(j.axis) * measured[i]).as_quat(scalar_first=True)),
            )
            node.remove(hinge)
            latched.add(j.link)
        else:
            # Preserve the hinge and its sensor slot. A zero transmission
            # prevents any control input from driving this passive coordinate.
            # The nominal rating only conditions the QP equality row.
            if status == "passive":
                motor.set("gear", "0")
                hinge.set("damping", str(damping))
                snapshot[n]["damping_Nm_s"] = damping
            eff = j.effort if status == "passive" else j.effort * scale
            motor.set("ctrlrange", num([-eff, eff]))
            table.append(replace(j, effort=eff, speed=j.speed * speed))
            mask.append(i)
    if (right_hand is not None or loadout is not None) and "fore_r" in absent:
        raise ValueError("A missing forearm cannot hold equipment")
    if left_shield_kg is not None and "fore_l" in absent:
        raise ValueError("A missing forearm cannot hold a shield")
    p.xml = ET.tostring(xml, encoding="unicode")
    p.model = mj.MjModel.from_xml_string(p.xml)
    p.parts = {k: b for k, b in source.parts.items() if k not in absent}
    p.blocks = {k: b for k, b in source.blocks.items() if k not in absent}
    p.gross = float(p.model.body_mass.sum())
    if not np.isclose(p.gross, sum(b["mass"] for b in p.blocks.values())):
        raise ArithmeticError("Missing-link mass mismatch")
    p.ports = []
    indices = []
    controls = checked({} if ports is None else ports, [j.name for j in source.ports], "ports")
    fractions = {k: number(z, "ports." + k, 0, 1) for k, z in controls.items()}
    for i, port in enumerate(source.ports):
        if port.link in absent:
            if fractions.get(port.name, 0) > 0:
                raise ValueError(f"{port.name}: mount is missing")
            continue
        p.ports.append(replace(port, limit=port.limit * fractions.get(port.name, 1.0)))
        indices.append(i)
    spec = dict(
        source.data, joints=articulated(table), ports=[j.record() for j in p.ports], links=p.blocks
    )
    result = Craft(
        name, p, measured, rates, mask, indices, latched, absent, table, spec, snapshot, fractions
    )
    if physical:
        from .contact import enable

        return enable(result, contact_law, emergency=emergency)
    p.clearance([result.q])
    return result
