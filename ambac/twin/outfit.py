"""Rigid payloads shared by the surveyed simulator and the interactive range.

Each solid is described in its held orientation about its mounting point.
Only the mounts change on transfer. Mass never belongs to the rack and the
hand at the same time. Coordinates of the new waist clips are assumptions.
"""

import json

import numpy as np
from scipy.spatial.transform import Rotation

from . import shoulder, transfer
from .mechanical import aggregate, box
from .ms_model import FOLDER, SABER_KG
from .ms_saber import PARTS

GEAR = FOLDER / "gear"
CHOICES = {"rx78": ("rifle", "saber"), "zaku": ("launcher", "axe")}
SHIELD_KG = 3000.0


def solid(name, pieces, **mount):
    part = aggregate({name: pieces}, (), sum(b["mass"] for b in pieces))[name]
    return dict(name=name, **part, **mount)


def hilt(reg):
    """Use the surveyed left post reflected about the vehicle midplane."""
    rack = json.loads((GEAR / "rx78/rack.json").read_text())
    axis = np.array(rack["axis"]) * [1, -1, 1]
    base = np.array(rack["a"]) * [1, -1, 1]
    grip = rack["length_m"] * rack["grip_fraction"]
    top = rack["end_m"] - grip
    bottom = rack["start_m"] - grip
    # Roll fixes how the palm closes around the cylindrical grip. Both
    # the local vertices and the rack use this basis, so the stowed
    # surface is still the exact reflection of the original post.
    tangent = np.cross(axis, [1, 0, 0])
    tangent /= np.linalg.norm(tangent)
    frame = np.column_stack([axis, tangent, np.cross(axis, tangent)])
    frame = frame @ Rotation.from_euler("x", transfer.HILT_ROLL, degrees=True).as_matrix()
    width = (top - bottom) / PARTS
    pieces = [
        box(SABER_KG / PARTS, [bottom + (i + 0.5) * width, 0, 0], [width] * 3) for i in range(PARTS)
    ]
    return solid(
        "saber",
        pieces,
        held_m=reg["anchor_m"],
        wrist_deg=0,
        rack_m=(base + grip * axis).tolist(),
        rack_axis=frame.tolist(),
        beam=dict(start_m=top + 0.02, radius_m=0.11, length_m=10.0),
        survey=rack,
    )


def equipment(key):
    """Load only the registered gear that belongs to this installation."""
    folder = GEAR / key
    reg = json.loads((folder / "registration.json").read_text())
    items = {}
    post = hilt(reg) if key == "rx78" else None
    racks, program = transfer.program(key, reg, post)
    for name in CHOICES[key]:
        if name == "saber":
            items[name] = post
            continue
        part = reg["items"][name]
        if name == "launcher":
            pieces, props = shoulder.mount(reg)
        else:
            grip = np.array(part["held_m"])
            pieces = [dict(b, center=(b["center"] - grip).tolist()) for b in part["boxes"]]
            props = {k: part[k] for k in ("root", "origin", "scale", "axis", "held_m", "wrist_deg")}
        seat, rotation = racks[name]
        if not np.isclose(np.linalg.det(rotation), 1):
            raise ValueError("Invalid weapon mount frame")
        items[name] = solid(
            name,
            pieces,
            rack_m=seat,
            rack_axis=rotation,
            **props,
        )
    if key == "rx78":
        r = json.loads((folder / "shield.json").read_text())
        items["shield"] = solid(
            "shield",
            [box(SHIELD_KG, [0, 0, 0], r["size_m"])],
            held_m=r["center_m"],
            **{
                k: r[k]
                for k in ("member", "sha256", "origin", "scale", "mount_to_center_m", "socket", "elbow")
            },
        )
    return dict(
        order=list(CHOICES[key]),
        items=items,
        transfer=program,
        wrist_bones=list(shoulder.HAND) if key == "zaku" else list(range(28, 33)),
        **{k: reg[k] for k in ("member", "sha256", "socket", "wrist", "elbow", "wrist_m", "anchor_m")},
    )


def carry_launcher(plant, item, mass):
    axis = np.asarray(item["held_axis"])
    grip = np.asarray(item["held_m"])
    shapes = []
    for b in item["boxes"]:
        rotated = box(b["mass"] * mass / item["mass"], (grip + axis @ b["center"]).tolist(), b["size"])
        shapes.append(dict(rotated, rotation=item["held_axis"]))
    plant.carry(shapes)
    plant.pose[4:8] = item["arm_deg"]
    plant.q[4:8] = np.deg2rad(plant.pose[4:8])
    plant.data["reference_pose_deg"] = plant.pose.copy()
    plant.data["shoulder_carry"] = {
        k: item[k] for k in ("held_m", "held_axis", "wrist_rotation", "arm_deg")
    }


def mount(plant, held):
    """A stable hand/rack configuration, with the left shield specified separately."""
    key = plant.name
    if key not in CHOICES or not isinstance(held, str) or held not in CHOICES[key]:
        raise ValueError("Unsupported loadout for this vehicle")
    data = equipment(key)
    for name in data["order"]:
        item = data["items"][name]
        carried = held == name
        if carried and name == "launcher":
            carry_launcher(plant, item, item["mass"])
            continue
        link = "fore_r" if carried else "hull"
        rotation = np.eye(3) if carried else np.array(item["rack_axis"])
        offset = np.array(item["held_m" if carried else "rack_m"])
        boxes = []
        for b in item["boxes"]:
            xyz = (offset + rotation @ b["center"]).tolist()
            if np.allclose(rotation, rotation.round(), atol=1e-12, rtol=0):
                component = box(b["mass"], xyz, (np.abs(rotation.round()) @ b["size"]).tolist())
            else:
                component = dict(box(b["mass"], xyz, b["size"]), rotation=item["rack_axis"])
            boxes.append(component)
        first = len(plant.parts[link])
        if name == "rifle" and not carried:
            for b in boxes:
                b["ignore_backpack"] = True
        plant._add_load(link, boxes)
        if not carried:
            plant.data["stowed"] = dict(
                item=name,
                first=first,
                count=len(boxes),
                link=link,
                ignore_plume=name == "rifle",
                position_m=offset.tolist(),
                attitude_wxyz=Rotation.from_matrix(rotation).as_quat(scalar_first=True).tolist(),
            )
    plant.data["loadout"] = held
