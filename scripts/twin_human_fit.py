"""Static registration of the pre-existing RX and Zaku rigs at their crown datum.

No motion tracks, numerical dynamics or user source assets are modified.
The only legal scale is one global factor applied to the helmet, all pivots,
the surface, the bind matrices, and the exported visual URDF together.
"""

import hashlib
import json
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parents[1] / "results/twin"
FOLDER = BASE / "profiles"


def read(path):
    raw = path.read_bytes()
    n = struct.unpack_from("<I", raw, 12)[0]
    return json.loads(raw[20 : 20 + n]), bytearray(raw[28 + n :])


def arr(d, b, i):
    a = d["accessors"][i]
    v = d["bufferViews"][a["bufferView"]]
    shape = {"VEC3": 3, "MAT4": 16, "VEC4": 4}[a["type"]]
    if "byteStride" in v:
        raise ValueError("Expected project exporter, not interleaved input")
    t = {5126: "<f4", 5121: "u1", 5123: "<u2"}[a["componentType"]]
    return np.frombuffer(
        b, offset=v["byteOffset"] + a.get("byteOffset", 0), dtype=t, count=shape * a["count"]
    ).reshape(-1, shape)


def landmarks(d, b):
    lo = np.full(3, np.inf)
    hi = -lo.copy()
    floor, crown, antenna = np.inf, -np.inf, -np.inf
    for pr in d["meshes"][0]["primitives"]:
        a = pr["attributes"]
        label = int(arr(d, b, a["JOINTS_0"])[0, 0])
        k = d["nodes"][d["skins"][0]["joints"][label]]["name"]
        p = arr(d, b, a["POSITION"])[:, [2, 0, 1]].astype(float)
        lo = np.minimum(lo, p.min(0))
        hi = np.maximum(hi, p.max(0))
        if k.startswith("foot_"):
            floor = min(floor, p[:, 2].min())
        if k == "hull":
            antenna = max(antenna, p[:, 2].max())
            # The Zaku antenna root is forward of x=.4 m. The RX V fins
            # are outboard of the small centreline strip at their tips.
            mid = p[(np.abs(p[:, 1]) < 0.36) & (p[:, 0] < 0.25)]
            if len(mid):
                crown = max(crown, mid[:, 2].max())
    return dict(
        sole_plane_m=floor,
        head_height_m=crown - floor,
        upper_hull_height_m=antenna - floor,
        bounds_m=[lo.tolist(), hi.tolist()],
        extent_m=(hi - lo).tolist(),
    )


def dump(doc, buf):
    js = json.dumps(doc, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode()
    js += b" " * ((-len(js)) % 4)
    return (
        struct.pack("<4sIII4s", b"glTF", 2, 28 + len(js) + len(buf), len(js), b"JSON")
        + js
        + struct.pack("<I4s", len(buf), b"BIN\0")
        + buf
    )


def build(key):
    dest = FOLDER / key
    folder = BASE / key
    desc = json.loads((folder / "appearance.json").read_text())
    data = json.loads((FOLDER / "catalog.json").read_text())[key]
    height = data["height_m"]
    source = folder / "rigged.glb"
    raw = landmarks(*read(source))
    doc, buf = read(folder / ("preview.glb" if key == "zaku" else "rigged.glb"))
    rest = landmarks(doc, buf)
    factor = height / rest["head_height_m"]
    for i in sorted({p["attributes"]["POSITION"] for p in doc["meshes"][0]["primitives"]}):
        v = arr(doc, buf, i)
        v *= factor
        doc["accessors"][i].update(min=v.min(0).tolist(), max=v.max(0).tolist())
    binds = arr(doc, buf, doc["skins"][0]["inverseBindMatrices"])
    binds[:, 12:15] *= factor
    for n in doc["nodes"]:
        if "translation" in n:
            n["translation"] = (np.array(n["translation"]) * factor).tolist()
    if doc.get("animations"):
        raise ValueError("Expected unanimated registration asset")
    doc["asset"].setdefault("extras", {}).update(
        datum="helmet crown to soles",
        target_m=height,
        source=data["height_source"],
        changes="AMBAC | model-specific SI scale, retained rigid skeleton, still pose",
    )
    blob = dump(doc, buf)
    (dest / "body.glb").write_bytes(blob)
    out = landmarks(*read(dest / "body.glb"))
    if abs(out["head_height_m"] - height) > 1.0e-5:
        raise AssertionError("Head height failed")
    path = folder / (key + "_visual.urdf")
    robot = ET.parse(path)
    for xyz in robot.findall(".//origin[@xyz]"):
        xyz.set("xyz", " ".join(f"{float(x) * factor:.12g}" for x in xyz.get("xyz").split()))
    for mesh in robot.findall(".//mesh"):
        mesh.set("scale", " ".join([f"{factor:.12g}"] * 3))
        mesh.set("filename", f"../../{key}/" + mesh.get("filename"))
    ET.indent(robot)
    robot.write(dest / (key + "_visual.urdf"), encoding="UTF-8", xml_declaration=True)
    joints = desc["joints"]
    pivots = {"hull": np.zeros(3)}
    for j in joints:
        j["origin"] = (np.array(j["origin"]) * factor).tolist()
        pivots[j["link"]] = pivots[j["parent"]] + j["origin"]
    points = {name: p.tolist() for name, p in pivots.items() if not name.endswith("_bearing")}
    bells = {
        r["name"]: dict(
            position_m=(factor * np.asarray(r["center"])).tolist(),
            axis=r["axis"],
            link=r["link"],
            outer_radius_m=r["radius_m"] * factor,
            ring_vertices=r["num_points"],
        )
        for r in desc["rims"]
    }
    title, author, url = desc["author"]
    info = dict(
        name=data["title"],
        source=dict(
            author=author, url=url, spec=data["height_source"], title=title, notice=desc["license"]
        ),
        source_sha256=desc["sha256"],
        datum="Static visual bind. Crown strip on trunk, |y| < .36 m and x < .25 m. Excludes aerial, gun and carried gear.",
        raw_full_m=raw,
        raw_preview_m=rest,
        nominal_fit_xyz=[factor] * 3,
        **out,
        joints=joints,
        pivots_m=points,
        visual_bells=bells,
        source_triangles=desc["stats"]["triangles"],
        triangles=desc["stats"]["preview_triangles"],
        glb_bytes=len(blob),
        glb_sha256=hashlib.sha256(blob).hexdigest(),
    )
    (dest / "appearance.json").write_text(
        json.dumps(info, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    )
    print(
        key,
        raw["head_height_m"],
        "preview",
        rest["head_height_m"],
        "->",
        out["head_height_m"],
        "scale",
        factor,
    )


if __name__ == "__main__":
    for name in ("rx78", "zaku"):
        build(name)
