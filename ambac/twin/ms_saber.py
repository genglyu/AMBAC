"""Measure and separate the left rack handle on the supplied RX, independently of the loose weapon.

The socket direction is fitted to the centroids of the two polygonal
rings. The accessory selection contains vertex indices, not copied faces.
"""

import argparse
import json

import numpy as np
from scipy.optimize import root
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial.transform import Rotation

from . import fleet
from .build import write
from .common import D2R, Joint, fk
from .mechanical import box
from .ms_inputs import UNPACKED, models_at
from .ms_model import GRIP_PROFILE, SABER_KG, measurements

REG = fleet.path("rx78", "rack")
SEAT = 0.70
SLIDE = 0.20
WRIST = "palm_l"
PARTS = 8


def registration(source):
    from .ms_cargo import binary
    from .ms_scan import ROT
    from .ms_shield import BODY, index

    with models_at(source) as files:
        body, sha = binary(files, BODY)
    base = measurements()["models"]["rx78"]
    if sha != base["sha256"]:
        raise ValueError("Run rack registration on the measured RX")
    scale = base["scale"]
    elbow, wrist, grip = [index(body, k) for k in (14, 15, 16)]
    if body.parent[grip] != wrist or body.parent[wrist] != elbow:
        raise ValueError("Left wrist hierarchy changed")

    def offset(node):
        return (body.world[node][:3, 3] - body.world[elbow][:3, 3]) @ ROT.T * scale

    # Primitive 2 contains the post, its cap and control, and the static socket base.
    mesh_id = 2
    surfaces = list(body.surfaces())
    surface = surfaces[mesh_id]
    first = sum(len(s.p) for s in surfaces[:mesh_id])
    v = (surface.p - base["origin_glb_m"]) @ ROT.T * scale
    u, labels = np.unique(np.round(v, 5), axis=0, return_inverse=True)
    idx = labels[surface.faces]
    edges = coo_matrix(
        (np.ones(idx.size), (idx.ravel(), np.roll(idx, 1, axis=1).ravel())), shape=(len(u), len(u))
    )
    _, comps = connected_components(edges, directed=False)
    parts = comps[labels]
    group = {int(k): v[parts == k] for k in np.unique(parts)}
    (barrel,) = [k for k, g in group.items() if np.ptp(g[:, 2]) > 2.0]
    moving = np.isin(parts, [k for k, g in group.items() if g[:, 2].max() > 6.0])
    if moving.sum() != 106 or np.ptp(moving[surface.faces].astype(int), axis=1).any():
        raise ValueError("Incomplete rack disassembly")
    tube = group[barrel]
    circles = []
    for ring in [tube[tube[:, 2] < 6], tube[tube[:, 2] > 7]]:
        _, i = np.unique(np.round(ring, 5), axis=0, return_index=True)
        if len(i) != 14:
            raise ArithmeticError("Expected fourteen vertices around each ring")
        circles.append(ring[i])
    a, b = [c.mean(0) for c in circles]
    length = np.linalg.norm(b - a)
    n = (b - a) / length
    radial = np.linalg.norm(np.cross(tube - a, n), axis=1)
    if np.ptp(radial) > 0.0001:
        raise ValueError("Noncircular measured shaft")
    shoulder = np.array(base["armour"]["l"]["pivot_m"])
    rho = np.linalg.norm(np.cross(a - shoulder, n))
    palm = offset(grip)
    upper = np.linalg.norm((body.world[elbow][:3, 3] - base["origin_glb_m"]) @ ROT.T * scale - shoulder)
    z = -palm[2]
    angle = np.arccos((rho - z) / upper)
    roll = np.arcsin(-palm[1] / (upper * np.sin(angle)))
    axial = upper * np.sin(angle) * np.cos(roll) + palm[0]
    fraction = (axial - (a - shoulder) @ n) / length
    across = (a - shoulder) - n * ((a - shoulder) @ n)
    # At the bound the wrist Y offset cancels the upper arm projection.
    # Choose handle +X toward the socket, in the direction -n.
    direction = -n
    Z = -across / rho
    R = np.column_stack([direction, np.cross(Z, direction), Z])
    U = Rotation.from_matrix(R) * Rotation.from_euler("ZY", [-roll, angle])
    shoulder_angles = U.as_euler("YXZ")
    shoulder_angles[0] *= -1
    witness = np.r_[shoulder_angles, angle, roll, 0.0]
    axis_gap = z + upper * np.cos(127 * D2R) - rho
    lower = float(np.min((v[moving] - a) @ n))
    top = float(np.max((v[moving] - a) @ n))
    return dict(
        sha256=sha,
        mesh=mesh_id,
        primitive=0,
        wrist=15,
        anchor=16,
        forearm=14,
        indices=np.flatnonzero(moving).tolist(),
        samples=[[int(i), *v[i].tolist()] for i in np.flatnonzero(moving)[::5]],
        first=first,
        count=len(v),
        faces=int(moving[surface.faces].all(1).sum()),
        wrist_m=offset(wrist).tolist(),
        palm_m=palm.tolist(),
        a=a.tolist(),
        b=b.tolist(),
        axis=n.tolist(),
        length_m=length,
        start_m=lower,
        end_m=top,
        grip_fraction=SEAT,
        draw_m=length * SLIDE,
        radius_m=float(radial.mean()),
        shoulder_m=shoulder.tolist(),
        upper_m=upper,
        wrist_locked=dict(
            elbow_min_deg=float(angle / D2R),
            radius_m=rho,
            shortfall_m=axis_gap,
            at_fraction=fraction,
            trial_deg=(witness / D2R).tolist(),
        ),
    )


def install(p):
    """Split the forearm mass at the measured wrist. Transfer one hilt exactly once."""
    rack = json.loads(REG.read_text())
    wrist = np.array(rack["wrist_m"])
    palm = np.array(rack["palm_m"]) - wrist
    pin = Joint(
        "wrist_pitch_l", "fore_l", WRIST, wrist.tolist(), [0, 1, 0], [-40.0, 40.0], 60000.0, 120.0 * D2R
    )
    p.joints = (*p.joints[:5], pin, *p.joints[5:])
    p.q = np.insert(p.q, 5, 0.0)
    p.pose.insert(5, 0.0)
    fore = p.parts["fore_l"]
    # The distal 600 kg includes the fingers, represented at the hand base.
    # Leave the bore open for grasp contact with the handle.
    fore[0] = box(fore[0]["mass"] - 600.0, [0.0, 0.0, -1.34], [1.20, 1.15, 2.78])
    p.parts[WRIST] = [box(600.0, [0.0, 0.14, -0.53], [0.94, 0.59, 1.14])]
    p.gross += SABER_KG
    held = p.profile == GRIP_PROFILE
    link = WRIST if held else "hull"
    length = rack["length_m"]
    start = np.array(rack["a"])
    n = np.array(rack["axis"])
    centers = length * (np.arange(PARTS) + 0.5) / PARTS
    # Isotropic elements preserve the same mass and inertia under the
    # rotation from the sloped rack to the hand's local +X axis.
    blocks = []
    for t in centers:
        center = palm + [SEAT * length - t, 0.0, 0.0] if held else start + t * n
        blocks.append(box(SABER_KG / PARTS, center.tolist(), [length / PARTS] * 3))
    p.parts[link].extend(blocks)
    p.data["rack"] = dict(
        rack,
        held=held,
        link=link,
        boxes=blocks,
        hand_m=palm.tolist(),
        beam=dict(length_m=10.0, radius_m=0.11, start_m=SEAT * length - rack["start_m"] + 0.02),
    )


def socket(q, plant):
    """Left grip centre and emitter axis in hull coordinates."""
    p = plant.data["rack"]
    x, R = fk(plant.joints[:6], q[..., :6])[WRIST]
    return x + R @ p["hand_m"], R[..., 0]


def grip(plant, fraction=SEAT):
    p = plant.data["rack"]
    axis = np.array(p["axis"])
    g = np.array(p["a"]) + fraction * p["length_m"] * axis

    def err(y):
        x, n = socket(np.r_[128 * D2R, y], plant)
        return np.r_[x - g, (n + axis)[:2]]

    sol = root(err, np.deg2rad([28, -9, 123, 0.8, -18]))
    q = np.r_[128 * D2R, sol.x]
    x, n = socket(q, plant)
    if max(np.linalg.norm(x - g), np.linalg.norm(n + axis)) > 1.0e-7:
        raise ValueError("Grip pose did not converge")
    return q


if __name__ == "__main__":
    from pathlib import Path

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path, default=UNPACKED)
    p.add_argument("--check", action="store_true")
    args = p.parse_args()
    data = registration(args.archive)
    if args.check:
        if data != json.loads(REG.read_text()):
            raise ValueError("Rack registration differs")
    else:
        write(REG, data)
    print(REG, data["length_m"], data["wrist_locked"])
