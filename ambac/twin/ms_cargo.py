"""Map the supplied RX and MS-06 equipment collections onto the hand sockets.

Only root and grip transforms, a handful of landmarks and coarse inertial
proxies are exported. Raw meshes remain in the local ZIP.
"""

import argparse
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .asset import Source
from .build import compile_urdf, urdf, write
from .common import D2R, fk
from .contact import enable
from .counterstroke import Manipulation
from .effort import Vehicle
from .flight import flight
from .mechanical import box
from .ms_aperture import gap, hits, load_mesh, skins, transform
from .ms_inputs import models_at
from .ms_model import FOLDER, Surveyed, measurements
from .ms_scan import FILES, ROT
from .ms_separation import shell
from .state_study import write_rows

OUT = FOLDER / "gear"
MOUNTS = {"rx78": (27, 28, 30), "zaku": (34, 35, 37)}
GROUPS = {
    "rx78": {"rifle": "wg_gnd_00", "launcher": "wj_gnd_00", "hilt": "at_g3g_00", "chain": "at_pgd_01"},
    "zaku": {"rifle": "we_zk2_00", "launcher": "wj_zk2_00", "axe": "at_zk2_00"},
}
MASS = 1500.0
GOAL = (23.0, 25.0, 0.0, 65.0)
SETTINGS = {
    "rx78": dict(rifle=(0.0, 0.0), launcher=(120.0, -12.0), hilt=(0.0, 0.0), chain=(0.0, 0.0)),
    "zaku": dict(rifle=(-30.0, -24.0), launcher=(165.0, 0.0), axe=(0.0, 0.0)),
}


@dataclass
class Piece:
    name: str
    meta: dict
    vertices: np.ndarray
    faces: np.ndarray


def binary(z, member):
    payload = z.read(member)
    with TemporaryDirectory() as tmp:
        file = Path(tmp) / "source.glb"
        file.write_bytes(payload)
        s = Source.__new__(Source)
        s.load(file)
    return s, sha256(payload).hexdigest()


def equipment(archive, key):
    spec = measurements()["models"][key]
    member = "weapons/" + FILES[key] + ".glb"
    with models_at(archive) as z:
        base, source = binary(z, spec["member"])
        gear, digest = binary(z, member)
    if spec["sha256"] != source:
        raise ValueError("Different arm rig")
    idx = {n["name"]: i for i, n in enumerate(base.obj["nodes"])}
    fore, wrist, grip = MOUNTS[key]
    a, b, c = [idx["Bone_" + str(j)] for j in (fore, wrist, grip)]
    if base.parent[c] != b or base.parent[b] != a:
        raise ValueError("Unexpected grip hierarchy")
    scale = spec["scale"]
    matrix = base.world[c][:3, :3]
    unit_scale = float(np.cbrt(np.linalg.det(matrix)))
    mount = (base.world[c][:3, 3] - base.world[a][:3, 3]) @ ROT.T * scale
    wrist_point = (base.world[b][:3, 3] - base.world[a][:3, 3]) @ ROT.T * scale
    reg = dict(
        member=member,
        sha256=digest,
        socket=grip,
        wrist=wrist,
        elbow=fore,
        anchor_m=mount.tolist(),
        wrist_m=wrist_point.tolist(),
        scale=scale * unit_scale,
        items={},
    )
    ids = {gear.obj["nodes"][i]["name"]: i for i in gear.obj["scenes"][0]["nodes"]}
    if set(ids) != set(GROUPS[key].values()):
        raise ValueError("Unexpected accessory collection")
    surfaces = list(gear.surfaces())
    nodes = [i for i, n in enumerate(gear.obj["nodes"]) if "mesh" in n]
    if len(surfaces) != len(nodes):
        raise ValueError("New primitive layout")
    results = {}
    for label, node in GROUPS[key].items():
        bone = next(
            j
            for j in gear.obj["nodes"][ids[node]]["children"]
            if gear.obj["nodes"][j]["name"] == "Bone_0"
        )
        anchor = gear.world[bone][:3, 3]
        grip_frame = gear.world[bone][:3, :3]
        item_scale = reg["scale"] / float(np.cbrt(np.linalg.det(grip_frame)))
        rotation = ROT @ (matrix / unit_scale) @ Rotation.from_matrix(grip_frame).as_matrix().T @ ROT.T
        np.testing.assert_allclose(rotation, np.eye(3), atol=0.0001)
        pts = []
        faces = []
        samples = []
        for j, m in zip(nodes, surfaces, strict=True):
            if gear.parent[j] != ids[node]:
                continue
            index = gear.obj["nodes"][j]["mesh"]
            v = (m.p - anchor) @ ROT.T * item_scale
            for n in np.unique([*v.argmin(0), *v.argmax(0)]):
                samples.append([index, 0, int(n), *v[n].tolist()])
            faces.extend(m.faces + len(pts))
            pts.extend(v)
        verts = np.asarray(pts)
        wrist_deg, grip_deg = SETTINGS[key][label]
        roll = Rotation.from_euler("z", wrist_deg, degrees=True).as_matrix()
        held = wrist_point + roll @ (mount - wrist_point)
        swing_deg = 9.0 if key == "zaku" and label == "launcher" else 0.0
        aim = roll @ Rotation.from_euler("YXY", [swing_deg, grip_deg, 90.0], degrees=True).as_matrix()
        record = dict(
            root=node,
            origin=anchor.tolist(),
            scale=item_scale,
            span_m=np.ptp(verts, axis=0).tolist(),
            samples=samples,
            wrist_deg=wrist_deg,
            grip_deg=grip_deg,
            swing_deg=swing_deg,
            held_m=held.tolist(),
            axis=aim.tolist(),
            rigid=label != "chain",
        )
        reg["items"][label] = record
        results[label] = Piece(label, record, verts, np.asarray(faces))
    return reg, results


def placed(obj):
    return obj.vertices @ np.array(obj.meta["axis"]).T + obj.meta["held_m"]


def proxies(obj, mass=MASS):
    if obj.name == "chain":
        raise ValueError("An extended chain is not a rigid payload")
    pts = placed(obj)
    # Divide the longitudinal span; preserve the actual lever of each
    # section. Volume weighting is a hypothesis, not material data.
    i = int(np.ptp(pts, axis=0).argmax())
    lo = float(pts[:, i].min())
    hi = float(pts[:, i].max())
    edges = np.linspace(lo, hi, 7)
    shapes = []
    for a, b in zip(edges[:-1], edges[1:], strict=True):
        v = pts[obj.faces]
        chosen = (v[:, :, i].min(axis=1) <= b) & (v[:, :, i].max(axis=1) >= a)
        coords = v[chosen].reshape(-1, 3).copy()
        coords[:, i] = np.clip(coords[:, i], a, b)
        size = np.maximum(0.02, np.ptp(coords, axis=0))
        centre = 0.5 * (coords.max(0) + coords.min(0))
        shapes.append(box(float(np.prod(size)), centre.tolist(), size.tolist()))
    volume = sum(x["mass"] for x in shapes)
    for x in shapes:
        x["mass"] *= mass / volume
    return shapes


def setup(key, folder, boxes):
    p = Surveyed(key, "ms_grille" if key == "rx78" else "ms_outer")
    if boxes:
        p.carry(boxes)
    path = folder / (key + ".urdf")
    urdf(p.name, p.blocks, p.ports, path, table=p.joints)
    p.xml = compile_urdf(path)
    p.model = mj.MjModel.from_xml_string(p.xml)
    enable(SimpleNamespace(plant=p, q=p.q, name=p.profile))
    path.with_suffix(".xml").write_text(p.xml)
    return p, Vehicle(p.name, model=p.model, description=p.data, table=p.joints)


def path_for(p, r, goal, compensate=True):
    weights = np.array(
        [91.0, 54.0, 40.0, 68.0, 45.0, 30.0, 35.0, 23.0, 21.0, 25.0, 45.0, 30.0, 35.0, 23.0, 21.0, 25.0]
    )
    return Manipulation(
        r, p.q, np.arange(4, 8), np.asarray([goal]) * D2R, weights if compensate else None
    )


def inspect(mesh, p, reg, obj, q):
    poses = fk(p.joints, q)
    bodies = skins(mesh, p)
    weapon = shell(placed(obj), obj.faces, np.zeros(3))
    # Retain the actual forearm even though it shares a dynamic link with
    # the payload. Exempt just the gripping hand and wrist joint seam.
    vertices, faces, bones, _ = mesh
    fore = faces[(bones[faces] == reg["elbow"]).all(1)]
    if not len(fore):
        raise ValueError("Missing forearm surface")
    bodies["fore_r"] = shell(vertices, fore, p.pivots["elbow_r"])
    hits_by_link = {}
    minimum = np.inf
    for i in range(len(q)):
        pose = {j: (pt[i], Q[i]) for j, (pt, Q) in poses.items()}
        for j, item in bodies.items():
            if j != "seam":
                transform(item, *pose[j])
        bodies.move(pose)
        transform(weapon, *pose["fore_r"])
        for key, body in bodies.items():
            if hits(weapon, body):
                hits_by_link.setdefault(str(key), i)
            d = gap(weapon, body)
            if d < minimum:
                minimum, nearest, at = d, str(key), i
    return dict(
        samples=len(q),
        hits=hits_by_link,
        min_gap_m=float(minimum),
        nearest_link=nearest,
        nearest_frame=at,
    )


def fly(p, r, mesh, reg, obj, nominal, folder):
    adjusted = path_for(p, r, GOAL)
    info = {}
    for mode, path in (("loaded", adjusted), ("reuse", nominal)):
        for res in (1, 2):
            z, row = flight(r, path, 3.0, settle=0.4, passive=True, resolution=res)
            check = inspect(mesh, p, reg, obj, z["qpos"][:, 7:])
            row["surface"] = check
            row["end_deg"] = np.rad2deg(z["qpos"][-1, 7:]).tolist()
            row["peak_angle_deg"] = max(row["path_error_deg"], row["hold_error_deg"])
            row["valid"] = bool(not check["hits"] and check["min_gap_m"] > 0 and row["hold_pass"])
            row["dt_s"] = 0.01 / res
            info[mode + ("_half" if res == 2 else "")] = row
            if res == 1:
                np.savez_compressed(folder / (mode + ".npz"), **z)
    write(folder / "result.json", info)
    return info


def machine(archive, key, output, mass=MASS):
    if not np.isfinite(mass) or mass <= 0:
        raise ValueError("Each rigid payload needs positive mass")
    target = output / key
    target.mkdir(parents=True, exist_ok=True)
    reg, items = equipment(archive, key)
    mesh = load_mesh(archive, key)
    with TemporaryDirectory() as tmp:
        p0, r0 = setup(key, Path(tmp), [])
    nominal = path_for(p0, r0, GOAL)
    z, empty = flight(r0, nominal, 3.0, settle=0.4, passive=True)
    write(target / "empty.json", empty)
    np.savez_compressed(target / "empty.npz", **z)
    reg.update(empty_kg=p0.gross, load_kg=mass, goal_deg=list(GOAL))
    rows = []
    for name, obj in items.items():
        out = obj.meta
        if not out["rigid"]:
            # Measurement only. Two extreme vertices are a scale reference,
            # not a cable simulation or a collision proxy.
            v = placed(obj)
            i = np.ptp(v, axis=0).argmax()
            out.update(
                ends_m=[v[v[:, i].argmin()].tolist(), v[v[:, i].argmax()].tolist()],
                survey=inspect(mesh, p0, reg, obj, p0.q[None]),
            )
            continue
        folder = target / name
        folder.mkdir(exist_ok=True)
        boxes = proxies(obj, mass)
        p, r = setup(key, folder, boxes)
        center = np.average([x["center"] for x in boxes], axis=0, weights=[x["mass"] for x in boxes])
        out.update(boxes=boxes, com_m=center.tolist())
        info = fly(p, r, mesh, reg, obj, nominal, folder)
        best = info["loaded"]
        row = dict(
            machine=key,
            item=name,
            load_kg=mass,
            span_m=max(out["span_m"]),
            arm_m=float(np.linalg.norm(center)),
            empty_kJ=empty["work_kJ"],
            positive_kJ=best["work_kJ"],
            reuse_kJ=info["reuse"]["work_kJ"],
            reuse_deg=info["reuse"]["peak_angle_deg"],
            corrected_deg=best["peak_angle_deg"],
            half_deg=info["loaded_half"]["peak_angle_deg"],
            half_kJ=info["loaded_half"]["work_kJ"],
            gap_m=min(x["surface"]["min_gap_m"] for x in info.values()),
            both_pass=all(info[k]["valid"] for k in ("loaded", "loaded_half")),
            reuse_pass=all(info[k]["valid"] for k in ("reuse", "reuse_half")),
        )
        rows.append(row)
        print(key, name, row["both_pass"], row["reuse_pass"], row["gap_m"], flush=True)
    write(target / "registration.json", reg)
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("archive", type=Path)
    ap.add_argument("--output", type=Path)
    ap.add_argument("--mass", type=float, default=MASS)
    a = ap.parse_args()
    if a.mass != MASS and a.output is None:
        ap.error("Choose a separate --output for custom masses")
    dest = a.output or OUT
    rows = [row for key in GROUPS for row in machine(a.archive, key, dest, a.mass)]
    write_rows("summary", rows, dest)


if __name__ == "__main__":
    main()
