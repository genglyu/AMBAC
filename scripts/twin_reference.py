"""Build local, standalone lightweight visual rigs and an offline inspection sheet.

Visual joint centres belong to the artwork's rest pose. These files are never
used by MuJoCo or the policy trainer. The numerical URDFs remain authoritative.
"""

import argparse
import base64
import json
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from .twin_landmarks import KEYS, NUMERIC, PUBLIC, RESULTS, ROOT, measure, sha, vec
else:
    from twin_landmarks import KEYS, NUMERIC, PUBLIC, RESULTS, ROOT, measure, sha, vec

OUT = PUBLIC / "study"
COLORS = {
    "porcelain": "b9cbd6",
    "ceramic": "e1e5df",
    "rim": "b44e38",
    "visor": "258e9b",
    "frame": "52677a",
    "steel": "8598a6",
    "graphite": "27343f",
    "liner": "3c4856",
    "amber": "e3a738",
    "shell": "8094b1",
    "indigo": "3b527b",
    "yellow": "e6b553",
    "eye": "f56894",
    "ochre": "b68c48",
    "earth": "937147",
    "alloy": "878881",
    "gasket": "403f41",
    "purple": "646097",
}
SWATCH = {name: i for i, name in enumerate(COLORS)}
TARGET = dict(ball=(0.40, 0.019), zeong=(0.60, 0.023), oggo=(0.43, 0.018))
CHANGES = "AMBAC | SI envelope fit, rigid joints and landmarks, decimation, new inspection materials. Static study."
SOURCE_TAG = "AMBAC · 机设核对 / STATIC"
ATTR = "https://creativecommons.org/licenses/by/4.0/"


def linear(name):
    rgb = np.array(list(bytes.fromhex(COLORS[name]))) / 255.0
    return np.where(rgb <= 0.04045, rgb / 12.92, ((rgb + 0.055) / 1.055) ** 2.4)


def paint(key, part, t, slots):
    # Source STLs have no authored materials. Colour boundaries follow the
    # casing, openings, actuator covers and exposed nozzle lips where possible.
    x, y, z = t.mean(1).T
    w = abs(y)
    result = np.full(len(t), SWATCH["steel"], dtype=int)

    def set_color(mask, name):
        result[mask] = SWATCH[name]

    if key == "oggo":
        set_color(np.isin(slots, [0, 3, 9, 11, 15, 18, 20, 21, 24, 25, 27]), "ochre")
        set_color(np.isin(slots, [2, 4, 10, 12, 13, 16, 17, 19, 22, 26, 28, 29, 30]), "frame")
        set_color(np.isin(slots, [1, 14, 31]), "graphite")
        set_color(np.isin(slots, [5, 32]), "rim")
        set_color(slots == 6, "purple")
        set_color(np.isin(slots, [7, 8]), "eye")
        if part.startswith("drum"):
            set_color((x < -2.5) & (result == SWATCH["frame"]), "liner")
        if part == "accessory_r":
            set_color(slots == 29, "gasket")
            set_color(slots == 30, "alloy")
        return result
    if key == "ball":
        if part == "hull":
            r = np.hypot(y, z - 0.32)
            set_color(z < 4.1, "porcelain")
            set_color((z > 4.1) & (z < 5.25), "frame")
            set_color((z > 5.25) & (x < 4), "porcelain")
            set_color((z > 5.25) & (x > 3.5), "liner")
            set_color((z > 5.25) & (x > 10.9), "steel")
            set_color((x < -3.25) & (z < -0.3), "frame")
            set_color((x < -4.75) & (z < -0.8), "graphite")
            set_color((z < -3.65) & (w < 2.15), "liner")
            set_color((z < -2.23) & (w > 2.15), "frame")
            set_color((x > 3.45) & (z < -2.4) & (w > 2.15), "amber")
            set_color((w > 4.33) & (z < 0), "liner")
            set_color((w > 4.68) & (z < 0), "rim")
            set_color((x > 2.95) & (r < 2.15), "rim")
            set_color((x > 2.95) & (r < 1.54), "liner")
            set_color((x > 2.94) & (r < 1.24), "visor")
        if part.startswith("upper"):
            set_color(z < -3.40, "frame")
            set_color((x > 4.15) & (z > -3.40), "porcelain")
            set_color((x > 7.9) & (z > -2.95), "liner")
        if part.startswith("fore"):
            set_color(x < 10.0, "porcelain")
            set_color(x >= 10.0, "frame")
            set_color(x > 12.6, "graphite")
        return result
    if part == "hull":
        set_color(z < 0, "shell")
        set_color((z >= 0) & (z < 1.35), "graphite")
        set_color(z > 1.35, "indigo")
        set_color((z < -6.5) & (w < 6.5), "liner")
        set_color(z < -8.05, "graphite")
        set_color((x > 4.15) & (z > 1.3) & (z < 3.6), "yellow")
    elif part == "head":
        set_color(z > 4, "shell")
        set_color((z < 6.72) & (z > 5.83) & (w < 1.8), "graphite")
        set_color((z < 6.64) & (z > 5.85) & (x > 3.35) & (w < 0.49), "eye")
    elif part.startswith("upper"):
        set_color(z < 1.75, "graphite")
        set_color(z > 1.75, "indigo")
    else:
        set_color(z < -2.05, "frame")
        set_color(z > -2.05, "shell")
        set_color((x > 4.35) & (z < -2.4), "liner")
    return result


def protect(v, src, dst, threshold):
    """Find edge, centroid and vertex witnesses on both sides of a reduction."""
    import trimesh

    def failed(samples, reference):
        mesh = trimesh.Trimesh(vertices=v, faces=reference, process=False)
        # Unreferenced vertices must not end up in the search structure.
        mesh.remove_unreferenced_vertices()
        query = trimesh.proximity.ProximityQuery(mesh)

        def check(pts):
            return (
                np.concatenate(
                    [query.on_surface(block)[1] for block in np.array_split(pts, 1 + len(pts) // 1024)]
                )
                > threshold
            )

        unique = np.unique(samples)
        edges = np.unique(
            np.sort(np.vstack([samples[:, [0, 1]], samples[:, [1, 2]], samples[:, [2, 0]]]), axis=1),
            axis=0,
        )
        return np.unique(
            np.r_[
                unique[check(v[unique])],
                edges[check(v[edges].mean(1))].ravel(),
                samples[check(v[samples].mean(1))].ravel(),
            ]
        )

    return np.union1d(failed(src, dst), failed(dst, src))


def refine(requests, batches):
    # The quadric threshold is a heuristic. Reject large local deviations,
    # even on non-manifold input. No edits to input geometry or mesh normals.
    pending = list(range(len(batches)))
    answers = [None] * len(pending)
    for attempt in range(9):
        with tempfile.TemporaryDirectory() as directory:
            a, b = [Path(directory) / s for s in ("input.json", "output.json")]
            a.write_text(json.dumps([requests[i] for i in pending], separators=(",", ":")))
            subprocess.run(["node", str(ROOT / "scripts/twin_simplify.mjs"), str(a), str(b)], check=True)
            response = json.loads(b.read_text())
        retry = []
        for i, result in zip(pending, response, strict=True):
            name, mat, v, src, keep = batches[i]
            dst = np.array(result["faces"], int).reshape(-1, 3)
            if len(src) == len(dst) and np.array_equal(src, dst):
                answers[i] = result
                continue
            tri = v[dst]
            area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
            bad = np.union1d(dst[area <= 1e-12].ravel(), protect(v, src, dst, 0.0249))
            if len(bad):
                keep[bad] = True
                if attempt >= 1:
                    keep[np.unique(src[np.isin(src, bad).any(1)])] = True
                if attempt >= 3:
                    requests[i]["tolerance"] *= 0.5
                if attempt >= 7:
                    requests[i]["ratio"] = 1.0
                requests[i]["locked"] = keep.astype(int).tolist()
                retry.append(i)
            else:
                answers[i] = result
        if not retry:
            return answers
        pending = retry
    raise ArithmeticError("Unable to bound sampled geometric deviations")


def simplify(key, parts, mats, info, *, painted=False):
    requests = []
    batches = []
    low, high = np.array(info["bounds_m"])
    for name, t in parts.items():
        ids = mats[name] if painted else paint(key, name, t, mats[name] if mats else None)
        for slot in np.unique(ids):
            a = t[ids == slot]
            verts, idx = np.unique(a.reshape(-1, 3), axis=0, return_inverse=True)
            indices = idx.reshape(-1, 3)
            # Explicitly protect dimensional extrema and the mouth rings.
            keep = ((abs(verts - low) < 1.0e-6) | (abs(verts - high) < 1.0e-6)).any(1)
            if painted and name == "hull":
                keep |= abs(np.linalg.norm(verts, axis=1) - 2.97) < 0.0005
            for m in info["visual_bells"].values():
                if m["link"] != name:
                    continue
                v = verts - m["position_m"]
                keep |= (abs(v @ np.asarray(m["axis"])) < 0.01) & (
                    np.linalg.norm(v, axis=1) < m.get("outer_radius_m", 0.9) + 0.045
                )
            ratio, tol = TARGET[key]
            requests.append(
                dict(
                    xyz=verts.ravel().tolist(),
                    faces=indices.ravel().tolist(),
                    locked=keep.astype(int).tolist(),
                    ratio=ratio,
                    tolerance=tol,
                )
            )
            batches.append((name, list(COLORS)[slot], verts, indices, keep))
    answers = refine(requests, batches)
    compact = {n: [] for n in parts}
    errors = []
    for result, (name, mat, v, _faces, keep) in zip(answers, batches, strict=True):
        f = np.array(result["faces"], int).reshape(-1, 3)
        if not len(f) or not np.isin(np.flatnonzero(keep), f).all():
            raise ArithmeticError(("Missing datum", name, mat))
        tri = v[f]
        doubled_area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
        if (doubled_area <= 1.0e-12).any():
            raise ArithmeticError(("Collapsed output triangle", name, mat))
        used, idx = np.unique(f, return_inverse=True)
        compact[name].append((mat, v[used], idx.reshape(-1, 3)))
        errors.append(result["error"])
    info.update(
        meshopt_max_error_m=max(errors),
        nominal_tolerance_m=TARGET[key][1],
        sample_acceptance_m=0.025,
        triangles_by_part={name: sum(len(f) for _, _, f in values) for name, values in compact.items()},
    )
    info["triangles"] = sum(info["triangles_by_part"].values())
    return compact


def skeleton(rig, info):
    # All visual pivots are world measurements in the static bind pose.
    # The SE(3) conversion below subtracts the parent exactly once.
    pivots = info["pivots_m"]
    tree = {"hull": dict(parent=None, offset=[0.0, 0.0, 0.0])}
    for j in rig["joints"]:
        name = j["link"]
        parent = j["parent"]
        tree[name] = dict(
            parent=parent,
            offset=vec(np.subtract(pivots[name], pivots[parent])),
            joint=j["name"],
            axis=j["axis"],
            limits_deg=j["limits_deg"],
            effort_Nm=j["effort_Nm"],
            speed_rad_s=j["speed_rad_s"],
        )
    for name, parent in (("head", "hull"), ("accessory_r", "drum_r")):
        if name in pivots:
            tree[name] = dict(
                parent=parent,
                offset=vec(np.subtract(pivots[name], pivots[parent])),
                joint="fixed_" + name,
            )
    for name, mark in info["visual_bells"].items():
        parent = mark["link"]
        axis = mark["axis"]
        rpy = [0.0, float(np.arctan2(np.hypot(*axis[:2]), axis[2])), float(np.arctan2(axis[1], axis[0]))]
        tree["jet_" + name] = dict(
            parent=parent,
            offset=vec(np.subtract(mark["position_m"], pivots[parent])),
            joint="mount_" + name,
            rpy=rpy,
        )
    return tree


def nums(values):
    return " ".join(f"{x:.10g}" for x in values)


def attribution(info):
    src = info["source"]
    return f"{src['author']} / {src['url']} / {src['notice']} / {CHANGES}"


def export_urdf(key, folder, parts, info, tree):
    # A visual-only chain like the existing RX/Zaku *_visual.urdf. There is
    # deliberately no mass or collision inferred from open, welded surfaces.
    root = ET.Element("robot", name=key + "_visual")
    root.append(ET.Comment(" " + attribution(info) + " "))
    defs = sorted({color for g in parts.values() for color, _, _ in g})
    for color in defs:
        ET.SubElement(
            ET.SubElement(root, "material", name=color), "color", rgba=nums([*linear(color), 1])
        )
    dest = folder / "meshes"
    dest.mkdir(exist_ok=True, parents=True)
    files = []
    for name, item in tree.items():
        link = ET.SubElement(root, "link", name=name)
        for color, v, f in parts.get(name, []):
            local = v - np.asarray(info["pivots_m"][name])
            path = dest / (name + "_" + color + ".obj")
            files.append(path)
            with path.open("w") as fp:
                fp.write("# " + attribution(info) + "\n")
                fp.write(f"o {name}_{color}\n")
                for x, y, z in local:
                    fp.write(f"v {x:.7f} {y:.7f} {z:.7f}\n")
                for a, b, c in f + 1:
                    fp.write(f"f {a} {b} {c}\n")
            vis = ET.SubElement(link, "visual", name=name + "_" + color)
            ET.SubElement(
                ET.SubElement(vis, "geometry"), "mesh", filename=path.relative_to(folder).as_posix()
            )
            ET.SubElement(vis, "material", name=color)
        if item["parent"] is None:
            continue
        joint = ET.SubElement(
            root, "joint", name=item["joint"], type="revolute" if "axis" in item else "fixed"
        )
        ET.SubElement(joint, "parent", link=item["parent"])
        ET.SubElement(joint, "child", link=name)
        ET.SubElement(joint, "origin", xyz=nums(item["offset"]), rpy=nums(item.get("rpy", [0, 0, 0])))
        if "axis" in item:
            ET.SubElement(joint, "axis", xyz=nums(item["axis"]))
            lo, hi = np.radians(item["limits_deg"])
            ET.SubElement(
                joint,
                "limit",
                lower=str(lo),
                upper=str(hi),
                velocity=str(item["speed_rad_s"]),
                effort=str(item["effort_Nm"]),
            )
    ET.indent(root)
    path = folder / (key + "_visual.urdf")
    path.write_bytes(ET.tostring(root, encoding="utf-8", xml_declaration=True) + b"\n")
    info["urdf_obj_total_bytes"] = sum(f.stat().st_size for f in [path, *files])
    return files


def export_glb(key, folder, parts, info, tree):
    # Three rigid axes X,Y,Z become Z,X,Y in the glTF viewer (Y up).
    # No transform tracks or weight deformation are used. A missing NORMAL
    # attribute explicitly requests flat normals under glTF 2.0.
    def basis(v):
        return np.asarray(v)[..., [1, 2, 0]]

    def pad(b, fill=b"\0"):
        return b + fill * ((-len(b)) % 4)

    data = bytearray()
    names = list(tree)
    mats = sorted({mat for batch in parts.values() for mat, _, _ in batch})
    materials = []
    for name in mats:
        material = dict(
            name=name,
            doubleSided=True,
            pbrMetallicRoughness=dict(
                baseColorFactor=[*vec(linear(name)), 1.0],
                metallicFactor=0.26 if name in ("steel", "frame", "liner") else 0.12,
                roughnessFactor=0.64,
            ),
        )
        if name in ("visor", "eye"):
            material["emissiveFactor"] = vec(0.25 * linear(name))
        materials.append(material)
    meta = {
        **info["source"],
        "changes": CHANGES,
        "inputSHA256": info["source_sha256"],
        "label": SOURCE_TAG,
        "axes": "glTF X left, Y up, Z forward in metres. glTF (Z,X,Y) = sim (X,Y,Z).",
    }
    if key != "oggo":
        meta["licenseRecord"] = ATTR
    doc = dict(
        asset=dict(
            version="2.0", generator="AMBAC rigid inspection", copyright=attribution(info), extras=meta
        ),
        scene=0,
        scenes=[dict(nodes=[0], name=info["name"])],
        nodes=[],
        meshes=[],
        materials=materials,
        accessors=[],
        buffers=[],
        bufferViews=[],
    )

    def add(array, index):
        if index and (array.max() >= 65535 or array.min() < 0):
            raise ArithmeticError("Index overflow")
        a = np.ascontiguousarray(array, dtype="<u2" if index else "<f4")
        view = dict(
            buffer=0, byteOffset=len(data), byteLength=a.nbytes, target=34963 if index else 34962
        )
        data.extend(pad(a.tobytes()))
        acc = dict(
            bufferView=len(doc["bufferViews"]),
            componentType=5123 if index else 5126,
            count=len(a),
            type="SCALAR" if index else "VEC3",
        )
        if not index:
            acc.update(min=a.min(0).tolist(), max=a.max(0).tolist())
        doc["accessors"].append(acc)
        doc["bufferViews"].append(view)
        return len(doc["accessors"]) - 1

    for name, item in tree.items():
        node = dict(name=name, translation=vec(basis(item["offset"])), extras={"frame": "sim", **item})
        children = [i for i, (n, g) in enumerate(tree.items()) if g["parent"] == name]
        if children:
            node.update(children=children)
        if "rpy" in item:
            q = Rotation.from_euler("xyz", item["rpy"]).as_quat()
            node["rotation"] = vec(q[[1, 2, 0, 3]])
        if name in parts:
            primitives = []
            for color, v, faces in parts[name]:
                local = basis(v - info["pivots_m"][name])
                primitives.append(
                    dict(
                        attributes={"POSITION": add(local, False)},
                        indices=add(faces.ravel(), True),
                        material=mats.index(color),
                    )
                )
            node["mesh"] = len(doc["meshes"])
            doc["meshes"].append(dict(name=name + "_visual", primitives=primitives))
        doc["nodes"].append(node)
    if len(doc["nodes"]) != len(names):
        raise AssertionError("Visual tree mismatch")
    doc["buffers"] = [dict(byteLength=len(data))]
    j = pad(json.dumps(doc, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode(), b" ")
    raw = (
        struct.pack("<4sII", b"glTF", 2, 28 + len(j) + len(data))
        + struct.pack("<I4s", len(j), b"JSON")
        + j
        + struct.pack("<I4s", len(data), b"BIN\0")
        + data
    )
    (folder / (key + ".glb")).write_bytes(raw)
    info.update(glb_sha256=sha(raw), glb_bytes=len(raw), materials=mats, rigid_nodes=len(names))
    return raw


def fitted_ball():
    if __package__:
        from .twin_ball_fit import adjust
    else:
        from twin_ball_fit import adjust
    info, parts, _, rig = measure("ball")
    colors = {n: paint("ball", n, x, None) for n, x in parts.items()}
    radius = json.loads((PUBLIC / "ball/01/inspection.json").read_text())["shell_radius_m"]
    return *adjust(info, parts, colors, SWATCH, radius), rig


def compile_model(key, *, aligned=False):
    info, parts, mats, rig = fitted_ball() if aligned else measure(key)
    compact = simplify(key, parts, mats, info, painted=aligned)
    tree = skeleton(rig, info)
    info["joints"] = tree
    info["changes"] = CHANGES
    info["rest"] = (
        "Zero is the visual source pose. Neutral axes and spans are display assumptions. No masses, contact geometry or animation."
    )
    if aligned:
        info["rest"] = (
            "Static drawing estimate. Upper and lower clamps are dressed as one link per side."
        )
        info["changes"] += (
            " Fitted shell, repositioned cannon and arms, detached and extended lower clamp."
        )
    folder = OUT / ("ball_aligned" if aligned else key)
    folder.mkdir(exist_ok=True, parents=True)
    files = export_urdf(key, folder, compact, info, tree)
    raw = export_glb(key, folder, compact, info, tree)
    # Prune only unreferenced OBJ files written by this exporter.
    for old in (folder / "meshes").glob("*.obj"):
        if old not in files and CHANGES in old.read_text()[:600]:
            old.unlink()
    (folder / "rig.json").write_text(
        json.dumps(info, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    )
    print(key, info["input_visible_triangles"], "->", info["triangles"], len(raw), "bytes")
    return info


def compress(data):
    return base64.b64encode(zlib.compress(data, 9)).decode("ascii")


def web():
    pack = {}
    calibrated = RESULTS / "profiles"
    cases = json.loads((NUMERIC / "mounts/summary.json").read_text())["cases"]
    fields = json.loads((calibrated / "fields.json").read_text())["cases"]
    for key in ("rx78", "zaku", *KEYS):
        human = key not in KEYS
        folder = calibrated / key if human else OUT / key
        info = json.loads((folder / ("appearance.json" if human else "rig.json")).read_text())
        raw = (folder / ("body.glb" if human else key + ".glb")).read_bytes()
        if sha(raw) != info["glb_sha256"]:
            raise ValueError("Recompile modified rig")
        rig = json.loads((calibrated / key / "rig.json").read_text())
        alternatives = {}
        trials = [x for x in fields if x["key"] == key and not x["pose"].startswith("feed")]
        for trial in trials:
            tag = trial["pose"]
            if tag != "nominal":
                directory = calibrated / "variants" / (key + "_" + tag)
                alternatives[tag] = json.loads((directory / "rig.json").read_text())
        for case in cases:
            if case["key"] == key:
                tag = case["pose"]
                directory = NUMERIC / "mounts" / (key + "_" + tag)
                alternatives["mount_" + tag] = json.loads((directory / "rig.json").read_text())
        pack[key] = dict(
            info=info,
            data=compress(raw),
            rig=rig,
            trials=trials,
            mounts=[r for r in cases if r["key"] == key],
            alternatives=alternatives,
        )
        if key == "ball":
            fit = OUT / "ball_aligned"
            aligned = json.loads((fit / "rig.json").read_text())
            metric = (fit / "ball.glb").read_bytes()
            if sha(metric) != aligned["glb_sha256"]:
                raise ValueError("Mismatched reference Ball")
            pack[key]["aligned"] = dict(info=aligned, data=compress(metric))
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "ref.json"
        path.write_text(json.dumps(pack, separators=(",", ":"), ensure_ascii=False, allow_nan=False))
        subprocess.run(
            [
                "node",
                str(ROOT / "viewer/twin/build.mjs"),
                str(path),
                str(PUBLIC / "index.html"),
                "reference",
            ],
            check=True,
        )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--models-only", action="store_true")
    group.add_argument("--web-only", action="store_true")
    args = ap.parse_args()
    if not args.web_only:
        entries = {key: compile_model(key) for key in KEYS}
        aligned = compile_model("ball", aligned=True)
        (RESULTS / "references/ball-aligned.json").write_text(
            json.dumps(
                {
                    k: aligned[k]
                    for k in (
                        "extent_m",
                        "bounds_m",
                        "glb_bytes",
                        "glb_sha256",
                        "registration",
                        "drawing",
                        "input_visible_triangles",
                        "triangles",
                        "visual_bells",
                        "fit",
                        "changes",
                        "source",
                    )
                },
                indent=2,
                ensure_ascii=False,
                allow_nan=False,
            )
            + "\n"
        )
        fields = [
            k
            for k in entries[KEYS[0]]
            if k
            in (
                "name",
                "extent_m",
                "source",
                "source_bytes",
                "input_visible_triangles",
                "source_triangles",
                "triangles",
                "triangles_by_part",
                "glb_bytes",
                "glb_sha256",
                "nominal_fit_xyz",
                "max_sample_error_m",
                "meshopt_max_error_m",
            )
        ]
        (RESULTS / "references/reduction.json").write_text(
            json.dumps(
                {key: {field: entries[key][field] for field in fields} for key in KEYS},
                indent=2,
                ensure_ascii=False,
            )
            + "\n"
        )
    if not args.models_only:
        web()
