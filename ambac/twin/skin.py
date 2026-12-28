"""Export one 20-axis glTF skin, reduced preview skin and URDF surfaces."""

import copy
import json
import struct
import subprocess
import tempfile
from pathlib import Path

import numpy as np

from . import ROOT
from .asset import Surface
from .rig import ATTRIBUTION, anchors, joints, native


def reduced(chunks):
    """Keep the painted shell and thin details. Decimate mechanical inserts."""
    new = dict(chunks)
    jobs = []
    with tempfile.TemporaryDirectory(prefix="ambac-mesh-") as tmp:
        root = Path(tmp)
        for (name, mat), s in chunks.items():
            if len(s.faces) < 2000:
                continue
            key = f"{name}_{mat}"
            np.asarray(s.faces, "<u4").tofile(root / (key + ".indices"))
            np.asarray(s.p, "<f4").tofile(root / (key + ".positions"))
            np.column_stack([s.n, s.uv]).astype("<f4").tofile(root / (key + ".attr"))
            ratio = {0: 0.48, 1: 0.025, 2: 0.12, 3: 0.08, 4: 0.26, 7: 0.46}.get(mat, 0.14)
            jobs.append((key, ratio, 0.025, 0.75 if mat in (0, 7) else 0.0))
        (root / "jobs.json").write_text(json.dumps(jobs))
        subprocess.run(["node", str(ROOT / "scripts/twin_lod.mjs"), str(root)], check=True)
        for k, s in chunks.items():
            path = root / (f"{k[0]}_{k[1]}.faces")
            if path.exists():
                f = np.fromfile(path, dtype="<u4").reshape(-1, 3)
                if len(f) > 0:
                    new[k] = Surface(s.p, s.n, s.uv, f, s.material, s.labels).subset(slice(None))
    return new


def material_uv(mat):
    return any("Texture" in x for x in list(mat) + list(mat["pbrMetallicRoughness"]))


def tangents(s):
    i, j, k = s.faces.astype("i4").T
    edges, delta = [(a[j] - a[i], a[k] - a[i]) for a in (s.p, s.uv)]
    den = delta[0][:, 0] * delta[1][:, 1] - delta[0][:, 1] * delta[1][:, 0]
    a = (edges[0] * delta[1][:, 1, None] - edges[1] * delta[0][:, 1, None]) * np.sign(den[:, None])
    b = (edges[1] * delta[0][:, 0, None] - edges[0] * delta[1][:, 0, None]) * np.sign(den[:, None])
    t, u = np.zeros_like(s.p), np.zeros_like(s.p)
    for v in (i, j, k):
        np.add.at(t, v, a)
        np.add.at(u, v, b)
    t -= s.n * (t * s.n).sum(1)[:, None]
    bad = np.linalg.norm(t, axis=1) < 1.0e-10
    t[bad] = np.cross(s.n[bad], np.eye(3)[np.abs(s.n[bad]).argmin(1)])
    t /= np.maximum(np.linalg.norm(t, axis=1)[:, None], 1.0e-12)
    sign = np.where((np.cross(s.n, t) * u).sum(1) > 0, 1.0, -1.0)
    return np.column_stack([native(t), sign])


def write_skin(key, src, chunks, output, ports=(), *, table=None, attachments=None, vertex_links=None):
    table = joints(key) if table is None else table
    attachments = attachments or {}
    links = ["hull", *(j.link for j in table), *attachments]
    parents = anchors(key)
    title, artist, url = ATTRIBUTION[key]
    info = {
        "asset": {
            "version": "2.0",
            "generator": "AMBAC / mechanical registration",
            "copyright": f"{title} by {artist} · CC BY 4.0 · {url} · mechanical rig adaptation",
        },
        "scene": 0,
        "scenes": [{"nodes": [0, 1]}],
        "nodes": [{"name": "skin_" + key, "mesh": 0, "skin": 0}, {"name": "hull"}],
        "bufferViews": [],
        "accessors": [],
        "images": [],
        "materials": copy.deepcopy(src.obj["materials"]),
    }
    for opt in ("textures", "extensionsUsed", "samplers"):
        if opt in src.obj:
            info[opt] = copy.deepcopy(src.obj[opt])
    nodes = info["nodes"]

    def child(parent, **data):
        nodes[links.index(parent) + 1].setdefault("children", []).append(len(nodes))
        nodes.append(data)

    buf = bytearray()

    def view(data, target=None):
        buf.extend(bytes(-len(buf) % 4))
        entry = {"buffer": 0, "byteOffset": len(buf), "byteLength": len(data)}
        if target:
            entry["target"] = target
        info["bufferViews"].append(entry)
        buf.extend(data)
        return len(info["bufferViews"]) - 1

    def field(data, form, ct=5126, target=34962, bounds=False):
        a = np.asarray(data, {5126: "<f4", 5121: "u1", 5125: "<u4", 5123: "<u2"}[ct])
        e = dict(bufferView=view(a.tobytes(), target), componentType=ct, type=form, count=len(a))
        if bounds:
            e.update(min=a.min(0).tolist(), max=a.max(0).tolist())
        info["accessors"].append(e)
        return len(info["accessors"]) - 1

    for j in table:
        parents[j.link] = parents[j.parent] + j.origin
        child(
            j.parent,
            name=j.link,
            translation=native(j.origin).tolist(),
            extras=dict(hinge=j.name, axis=native(j.axis).tolist(), limits=j.range.tolist()),
        )
    for name, (parent, offset) in attachments.items():
        parents[name] = parents[parent] + offset
        child(parent, name=name, translation=native(offset).tolist(), extras={"socket": parent})
    for jet in ports:
        from scipy.spatial.transform import Rotation

        a = native(jet.axis)
        z = np.array([0, 0, 1.0])
        R = Rotation.align_vectors(a, z)[0]
        child(
            jet.link,
            name="jet_" + jet.name,
            translation=native(jet.pos).tolist(),
            rotation=R.as_quat().tolist(),
            extras={"forceAxis": "+Z", "limitN": jet.limit, "group": jet.group},
        )
    ibm = np.tile(np.eye(4), (len(links), 1, 1))
    ibm[:, 3, :3] = -native(np.array([parents[k] for k in links]))
    info["skins"] = [
        dict(
            name=f"{key}_{len(table)}",
            joints=list(range(1, 1 + len(links))),
            skeleton=1,
            inverseBindMatrices=field(ibm, "MAT4", target=None),
        )
    ]
    for i, im in enumerate(src.obj["images"]):
        info["images"].append(dict(bufferView=view(src.image(i)), mimeType=im["mimeType"]))
    primitives = []
    for (link, mat), s in chunks.items():
        slot = np.zeros((len(s.p), 4), "u1")
        slot[:, 0] = links.index(link)
        if vertex_links is not None:
            slot[:, 0] = [links.index(vertex_links[i]) for i in s.labels]
        weights = np.zeros((len(s.p), 4), "f4")
        weights[:, 0] = 1
        # Skin the two flexible Zaku knee pipes to both ends. The URDF
        # representation keeps each pipe with its lower leg.
        if key == "zaku" and link.startswith("shin"):
            mask = np.isin(s.labels, [352, 796])
            if mask.any():
                h = parents[link][2]
                u = np.clip((s.p[mask, 2] - h + 1.4) / 2.6, 0.0, 1.0)
                w = u * u * (3 - 2 * u)
                slot[mask, 1] = links.index("thigh_" + link[-1])
                weights[mask, 0] = 1 - w
                weights[mask, 1] = w
                slot[weights == 0] = 0
        data = {
            "POSITION": field(native(s.p), "VEC3", bounds=True),
            "NORMAL": field(native(s.n), "VEC3"),
            "JOINTS_0": field(slot, "VEC4", 5121),
            "WEIGHTS_0": field(weights, "VEC4"),
        }
        if material_uv(info["materials"][mat]):
            data["TEXCOORD_0"] = field(s.uv, "VEC2")
        if "normalTexture" in info["materials"][mat]:
            data["TANGENT"] = field(tangents(s), "VEC4")
        primitives.append(
            dict(
                attributes=data,
                indices=field(s.faces.ravel(), "SCALAR", 5125, 34963),
                material=mat,
                extras={"link": link},
            )
        )
    # The RX accessory layer has its own material, unused once detached.
    used = sorted({p["material"] for p in primitives})
    info["materials"] = [info["materials"][i] for i in used]
    for p in primitives:
        p["material"] = used.index(p["material"])
    info["meshes"] = [dict(name=key + "_flight", primitives=primitives)]
    buf.extend(bytes(-len(buf) % 4))
    info["buffers"] = [dict(byteLength=len(buf))]
    data = json.dumps(info, ensure_ascii=False, separators=(",", ":")).encode()
    data += b" " * (-len(data) % 4)
    with output.open("wb") as f:
        f.write(struct.pack("<4sIII4s", b"glTF", 2, 28 + len(data) + len(buf), len(data), b"JSON"))
        f.write(data)
        f.write(struct.pack("<I4s", len(buf), b"BIN\0"))
        f.write(buf)


def write_obj(key, src, chunks, output, *, centres=None):
    """One textured OBJ per rigid link, x forward and z up, in metres."""
    output.mkdir(exist_ok=True)
    materials = src.obj["materials"]
    with (output / "surface.mtl").open("w") as f:
        for i, mat in enumerate(materials):
            pbr = mat["pbrMetallicRoughness"]
            color = np.asarray(pbr.get("baseColorFactor", [1, 1, 1]))[:3] ** (1 / 2.2)
            print("newmtl mat" + str(i), file=f)
            print("Kd", *color, file=f)
            if "baseColorTexture" in pbr:
                n = src.obj["textures"][pbr["baseColorTexture"]["index"]]["source"]
                name = f"surface{n}.png"
                (output / name).write_bytes(src.image(n))
                print("map_Kd", name, file=f)
    for name, base in (centres or anchors(key)).items():
        with (output / (name + ".obj")).open("w") as f:
            f.write("mtllib surface.mtl\no " + name + "\n")
            first = 1
            for (link, mat), s in chunks.items():
                if name != link:
                    continue
                f.write(f"usemtl mat{mat}\n")
                np.savetxt(f, s.p - base, fmt="v %.6f %.6f %.6f")
                np.savetxt(f, s.n, fmt="vn %.6f %.6f %.6f")
                np.savetxt(f, s.uv * [1, -1] + [0, 1], fmt="vt %.7f %.7f")
                for i, j, k in s.faces + first:
                    f.write(f"f {i}/{i}/{i} {j}/{j}/{j} {k}/{k}/{k}\n")
                first += len(s.p)
