"""Local MSN-02 bind repair and independent socket / skin measurements.

Read the supplied archive without modifying it. Generate a separate, locally
held GLB at the assembled ready pose. Preserve node naming, hierarchy,
weights and textures. The physical calibration does not require this file.
"""

import argparse
import hashlib
import json
import struct
from pathlib import Path
from tempfile import TemporaryDirectory

import fcl
import numpy as np
from scipy.spatial.transform import Rotation

from . import ROOT
from .asset import Source
from .build import write
from .clearance import obj
from .common import D2R, fk
from .condition import template
from .ms_audit import mesh_data, transformed
from .ms_inputs import models_at
from .ms_model import FOLDER, measurements
from .ms_scan import ROT
from .ms_trials import archive, load
from .state_study import write_rows

LOCAL = ROOT / ".local-study" / "registered" / "MSN-02-mounted.glb"


def matrix(R, v):
    m = np.eye(4)
    m[:3, :3] = R
    m[:3, 3] = v
    return m


def rigid_map(p, q):
    old = fk(p.joints, np.zeros_like(q))
    target = fk(p.joints, q)
    return {link: matrix(R, x - R @ old[link][0]) for link, (x, R) in target.items()}


def transforms(src, p, lookup):
    base = p.scan
    C = base["scale"] * ROT
    change = matrix(C, -C @ base["origin_glb_m"])
    frames = rigid_map(p, p.q)
    dock = {m["bone"]: matrix(m["rotation"], m["translation_m"]) for m in base["mounts"].values()}
    result = []
    for index in range(len(src.parent)):
        i = index
        while i >= 0:
            name = src.obj["nodes"][i]["name"]
            if name.startswith("Bone_") and name[5:].isdigit():
                break
            i = src.parent[i]
        if i < 0:
            result.append(np.eye(4))
            continue
        bone = int(name[5:])
        target = frames[lookup[bone]] @ dock.get(bone, np.eye(4))
        result.append(np.linalg.solve(change, target @ change))
    return np.array(result)


def rebake(path, base, destination):
    p = template("zeong_ms")
    mesh = mesh_data(path, "zeong")
    src = Source.__new__(Source)
    src.load(path)
    src.bin = bytearray(src.bin)
    if len(src.obj["skins"]) != 1 or "animations" in src.obj:
        raise ValueError("Expected one static rig")
    delta = transforms(src, p, mesh[3])
    world = delta @ src.world
    # Rebase both the actual vertices AND each inverse bind. This ensures
    # that unskinned previews, editors and normal glTF playback agree.
    nodes = src.obj["nodes"]
    skin = src.obj["skins"][0]
    primitives = [pr for n in nodes if "mesh" in n for pr in src.obj["meshes"][n["mesh"]]["primitives"]]
    originals = list(src.surfaces())
    for pr, m in zip(primitives, originals, strict=True):
        a = pr["attributes"]
        if not np.allclose(src.array(a["WEIGHTS_0"]).max(1), 1.0, atol=1.0e-7):
            raise ValueError("Not a rigid subset")
        g = delta[m.labels]
        xyz = src.array(a["POSITION"])
        xyz[:] = np.einsum("nij,nj->ni", g[:, :3, :3], m.p) + g[:, :3, 3]
        src.array(a["NORMAL"])[:] = np.einsum("nij,nj->ni", g[:, :3, :3], m.n)
        src.obj["accessors"][a["POSITION"]].update(min=xyz.min(0).tolist(), max=xyz.max(0).tolist())
    src.array(skin["inverseBindMatrices"])[:] = (
        np.linalg.inv(world[skin["joints"]]).transpose(0, 2, 1).reshape(-1, 16)
    )
    for i, n in enumerate(nodes):
        parent = src.parent[i]
        if parent < 0 or np.allclose(delta[i], delta[parent], atol=1e-11):
            continue
        local = np.linalg.solve(world[parent], world[i])
        scales = np.linalg.norm(local[:3, :3], axis=0)
        R = local[:3, :3] / scales
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-5)
        n.pop("matrix", None)
        n.update(
            translation=local[:3, 3].tolist(),
            rotation=Rotation.from_matrix(R).as_quat().tolist(),
            scale=scales.tolist(),
        )
    src.obj["asset"].setdefault("extras", {}).update(
        ambac=dict(source_sha256=base["sha256"], profile=p.profile, pose_deg=p.pose, rebased=True)
    )
    encoded = json.dumps(src.obj, ensure_ascii=False, separators=(",", ":")).encode()
    encoded += b" " * (-len(encoded) % 4)
    header = struct.pack("<4sIII4s", b"glTF", 2, 28 + len(encoded) + len(src.bin), len(encoded), b"JSON")
    data = header + encoded + struct.pack("<I4s", len(src.bin), b"BIN\0") + src.bin
    destination.parent.mkdir(parents=True, exist_ok=True)
    corrected = Source.__new__(Source)
    with TemporaryDirectory(dir=destination.parent) as tmp:
        output = Path(tmp) / "rebased.glb"
        output.write_bytes(data)
        corrected.load(output)
        samples = list(corrected.surfaces())
        observed = (np.vstack([m.p for m in samples]) - base["origin_glb_m"]) @ ROT.T * base["scale"]
        expected, _ = transformed(mesh, p, p.q)
        error = np.linalg.norm(expected - observed, axis=1)
        if error.max() > 2.0e-5:
            raise ArithmeticError(f"New bind mismatch {error.max()}")
        assert all(src.image(i) == corrected.image(i) for i in range(len(src.obj["images"])))
        for old, new in zip(originals, samples, strict=True):
            np.testing.assert_array_equal(old.faces, new.faces)
            np.testing.assert_array_equal(old.labels, new.labels)
        output.replace(destination)
    return dict(
        source=base["sha256"],
        sha256=hashlib.sha256(data).hexdigest(),
        vertices=len(error),
        vertex_error_max_m=float(error.max()),
        pose_deg=p.pose,
        texture_count=len(src.obj["images"]),
    )


def skin_gap(mesh, p, q, side):
    v, faces = transformed(mesh, p, q)
    bones = mesh[2][faces]
    unit = 16 if side == "l" else 26
    a = obj(v, faces[(bones == unit).all(1)])
    b = obj(v, faces[np.isin(bones, [3, 4, 5, 7, 8, 9, 32, 33, 34, 35, 43, 45]).all(1)])
    contact = fcl.collide(a, b, fcl.CollisionRequest(), fcl.CollisionResult()) > 0
    gap = fcl.distance(a, b, fcl.DistanceRequest(), fcl.DistanceResult())
    return contact, float(max(0.0, gap))


def examples():
    from .ms_holdout import packet

    p = template("zeong_ms")
    yield "datum", np.zeros_like(p.q), "lr"
    yield "ready", p.q, "lr"
    for item in archive():
        if item["key"] == "zeong":
            yield from example(item["id"], load(item, "matched").job["state"], p)
    for i in range(20, 60):
        t = packet("zeong", i)
        yield from example(t.name, t.job["state"], p)


def example(name, state, p):
    limbs = state.get("limbs", {})
    sides = "".join(
        s for s, k in zip("lr", ("left_arm", "right_arm"), strict=True) if limbs.get(k) != "missing"
    )
    q = [
        state.get("joints", {}).get(j.name, {}).get("angle_deg", a)
        for j, a in zip(p.joints, p.pose, strict=True)
    ]
    yield name, np.array(q) * D2R, sides


def inspect(path):
    mesh = mesh_data(path, "zeong")
    p = template("zeong_ms")
    for name, q, sides in examples():
        for side in sides:
            hit, dist = skin_gap(mesh, p, q, side)
            yield dict(id=name, side=side, hull_overlap=hit, skin_gap_m=dist)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("archive", type=Path)
    cli.add_argument("--output", type=Path, default=LOCAL)
    a = cli.parse_args()
    base = measurements()["models"]["zeong"]
    if a.archive.resolve() == a.output.resolve() or a.output.suffix.lower() != ".glb":
        raise ValueError("Use a separate .glb destination")
    with models_at(a.archive) as z, TemporaryDirectory() as tmp:
        path = Path(tmp) / "MSN-02.glb"
        path.write_bytes(z.read(base["member"]))
        out = rebake(path, base, a.output)
        print(out, flush=True)
        FOLDER.mkdir(exist_ok=True, parents=True)
        write(FOLDER / "mount.json", out)
        rows = list(inspect(path))
        write_rows("hand_clearance", rows, FOLDER)
        print("intersections", [(m["id"], m["side"]) for m in rows if m["hull_overlap"]])


if __name__ == "__main__":
    main()
