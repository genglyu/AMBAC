"""Recenter, partition and validate a static display copy of the MP-02A PMD.

Run with NumPy and Python 3. The archived local source must match the
inspected archive member. No code is executed from the input file. No game
assets, animation clips, morphs, skinning or physics data are embedded.
"""

import hashlib
import io
import json
import math
import struct
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ORIGINAL = "b350e1067dff0f4fb60c03a3441c781c7421c30fc29a80f7fd2ba09b6f2692c4"
ARCHIVE = "https://archive.org/details/ma-05-ad-big-rang-and-oggo-MMD"
SOURCE = "https://bowlroll.net/file/7609"
AUTHOR = "ハイドボンブ（ミ・クベP）"
NOTICE = "Original model by ハイドボンブ（ミ・クベP）. Modification, reuse and sharing modified models allowed. Unmodified redistribution prohibited."
SIZE_M = 14.7
SIGNS = np.array([1.0, 1.0, -1.0])
NAMES = {2: "hull", 3: "head"}
for side, offset in (("l", 0), ("r", 18)):
    for i, label in (
        (5, "drum"),
        (7, "shoulder"),
        (8, "upper"),
        (10, "elbow"),
        (12, "fore"),
        (14, "piston"),
        (15, "hand"),
        (17, "thumb1"),
        (18, "thumb2"),
        (20, "finger1"),
        (21, "finger2"),
    ):
        NAMES[i + offset] = f"{label}_{side}"

DTYPE = np.dtype(
    [
        ("xyz", "<f4", (3,)),
        ("normal", "<f4", (3,)),
        ("uv", "<f4", (2,)),
        ("bones", "<u2", (2,)),
        ("weight", "u1"),
        ("edge", "u1"),
    ]
)


def decode(buf):
    return buf.split(b"\0")[0].decode("cp932")


def load():
    blob = (HERE / "oggo.pmd").read_bytes()
    if hashlib.sha256(blob).hexdigest() != ORIGINAL:
        raise ValueError("Expected the original 686817-byte オッゴ.pmd from the documented release")
    f = io.BytesIO(blob)

    def read(fmt):
        record = struct.Struct("<" + fmt)
        return record.unpack(f.read(record.size))

    if f.read(3) != b"Pmd" or read("f")[0] != 1 or decode(read("20s")[0]) != "オッゴ":
        raise ValueError("Not the expected PMD")
    note = decode(f.read(256))
    if AUTHOR not in note:
        raise ValueError("Unexpected author")
    vertices = np.frombuffer(f.read(read("I")[0] * DTYPE.itemsize), dtype=DTYPE)
    triangles = np.frombuffer(f.read(read("I")[0] * 2), dtype="<u2").reshape(-1, 3)
    materials = [read("11f2BI20s") for _ in range(read("I")[0])]
    bones = [read("20sHHBH3f") for _ in range(read("H")[0])]
    if read("H")[0] != 0 or any(decode(m[-1]) for m in materials):
        raise ValueError("Unexpected IK or texture dependency")
    morphs = []
    for _ in range(read("H")[0]):
        name, count, kind = read("20sIB")
        morphs.append(dict(name=decode(name), count=count, kind=kind))
        f.seek(16 * count, 1)
    if len(vertices) != 10223 or len(triangles) != 19102 or len(bones) != 41 or len(morphs) != 18:
        raise ValueError("Unexpected part count")
    return vertices, triangles, materials, bones, morphs


def floats(x):
    return np.asarray(x, dtype=float).round(8).tolist()


def sim(x):
    return floats(np.asarray(x)[..., [2, 0, 1]])


def bounds(x):
    lo, hi = x.min(0), x.max(0)
    return dict(
        min_glb_m=floats(lo),
        max_glb_m=floats(hi),
        width_height_length_m=floats(hi - lo),
        min_sim_m=sim(lo),
        max_sim_m=sim(hi),
    )


def normalized(x):
    lengths = np.linalg.norm(x, axis=1, keepdims=True)
    if not np.all(np.isfinite(lengths) & (lengths > 0)):
        raise ValueError("Invalid normal")
    return x / lengths


def pad(blob, fill=b"\0"):
    return blob + fill * ((-len(blob)) % 4)


def build():
    v, t, materials, bones, morphs = load()
    indices = np.repeat(np.arange(len(materials)), [m[-2] // 3 for m in materials])
    if len(indices) != len(t) or t.max() >= len(v) or not np.isin(v["weight"], [0, 100]).all():
        raise ValueError("PMD index or weight mismatch")
    # PMD weight is the percentage for the first of two bone indices.
    bone = np.where(v["weight"] == 100, v["bones"][:, 0], v["bones"][:, 1])
    P = v["xyz"].astype(float)
    tri = P[t]
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    # Zero-state accessory morphs are collapsed into tiny point clusters.
    # Twice-area in the source has a clean gap from 1e-7 to 2e-6.
    valid = np.linalg.norm(cross, axis=1) > 1e-7
    if valid.sum() != 10170 or np.ptp(bone[t[valid]], axis=1).any():
        raise ValueError("Cannot partition an attached triangle")
    scale = SIZE_M / np.ptp(P[np.unique(t[valid]), 0])
    center = np.array(bones[2][-3:])
    points = (P - center) * SIGNS * scale
    anchors = (np.asarray([b[-3:] for b in bones]) - center) * SIGNS * scale
    normals = normalized(v["normal"].astype(float) * SIGNS)
    # Reflect the PMD Z axis, reverse CCW winding, and resolve the few
    # original inconsistent faces using their existing vertex normals.
    faces = t[:, [0, 2, 1]].copy()
    misoriented = (np.einsum("ij,ij->i", cross, v["normal"][t].mean(1)) < 0) & valid
    faces[misoriented] = t[misoriented]
    keep = points[faces[valid]]
    cross2 = np.cross(keep[:, 1] - keep[:, 0], keep[:, 2] - keep[:, 0])
    dot = np.einsum("ij,ij->i", cross2, normals[faces[valid]].mean(1))
    if np.min(dot) < -1.0e-10:
        raise ValueError("Winding mismatch")
    info = {
        "source": SOURCE,
        "author": AUTHOR,
        "archive": ARCHIVE,
        "rights": NOTICE,
        "source_file": "オッゴ.pmd",
        "source_sha256": ORIGINAL,
        "source_counts": dict(
            vertices=len(v), triangles=len(t), materials=len(materials), bones=len(bones)
        ),
        "source_morphs": morphs,
        "remap": {
            "unit": "metre",
            "glb": "right-handed +X left, +Y up, +Z forward",
            "sim": "right-handed +X forward, +Y left, +Z up",
            "pmd_origin_xyz": floats(center),
            "metres_per_source_unit": float(scale),
            "pmd_to_glb": "((x,y,z)-pmd_origin_xyz) * (1,1,-1) * metres_per_source_unit",
            "glb_to_sim": "(z,x,y)",
            "width_reference_m": SIZE_M,
            "basis": "Rest pose, nominal full width. Model origin is the hull pivot, not the centre of mass.",
        },
        "original_summary": "Zero morph weights. The stock right-side load is separated as accessory_r. No deformed or alternative weapons are included.",
        "glb_bounds": bounds(keep.reshape(-1, 3)),
        "discarded_collapsed_triangles": int((~valid).sum()),
        "repaired_source_faces": int(misoriented.sum()),
        "parts": {},
        "main_outlets": {},
    }
    doc = dict(
        asset={
            "version": "2.0",
            "generator": "AMBAC static mechanical inspection",
            "copyright": NOTICE,
            "extras": {
                "source": SOURCE,
                "archive": ARCHIVE,
                "author": AUTHOR,
                "changes": "Rigid partitions, SI axes and scale, stripped hidden accessories, material translation, repaired winding.",
            },
        },
        scene=0,
        scenes=[dict(nodes=[0], name="MP-02A static inspection")],
        nodes=[],
        meshes=[],
        materials=[],
        buffers=[],
        bufferViews=[],
        accessors=[],
    )
    binary = bytearray()

    def put(array, kind):
        is_index = kind == "SCALAR"
        dtype = "<u2" if is_index else "<f4"
        array = np.ascontiguousarray(array, dtype=dtype)
        offset = len(binary)
        binary.extend(pad(array.tobytes()))
        loc = dict(
            buffer=0, byteOffset=offset, byteLength=array.nbytes, target=34963 if is_index else 34962
        )
        item = dict(
            bufferView=len(doc["bufferViews"]),
            componentType=5123 if is_index else 5126,
            count=len(array),
            type=kind,
        )
        if not is_index:
            item.update(min=array.min(0).tolist(), max=array.max(0).tolist())
        doc["bufferViews"].append(loc)
        doc["accessors"].append(item)
        return len(doc["accessors"]) - 1

    slots = {}
    for i in np.unique(indices[valid]):
        m = materials[i]
        slots[i] = len(doc["materials"])
        # Preserve source numeric diffuse coefficients and opacity. PMD toon
        # ramps have no direct glTF equivalent. Keep all original parameters.
        original = dict(
            index=int(i),
            diffuse_rgba=list(m[:4]),
            shininess=m[4],
            specular=list(m[5:8]),
            ambient=list(m[8:11]),
            toon_index=m[11],
            edge_flag=m[12],
        )
        mat = dict(
            name=f"PMD_{i:02d}",
            extras={"pmd": original},
            pbrMetallicRoughness=dict(
                baseColorFactor=list(m[:4]),
                metallicFactor=0.0,
                roughnessFactor=math.sqrt(2.0 / (m[4] + 2.0)),
            ),
        )
        if m[3] < 1.0:
            mat.update(alphaMode="BLEND", doubleSided=True)
        doc["materials"].append(mat)
    ids = {}
    total = 0
    partition = np.where(indices >= 29, 100, bone[faces[:, 0]])
    if set(partition[valid]) != set(NAMES) | {100}:
        raise ValueError("Unexpected rigid group")
    for part, name in [*NAMES.items(), (100, "accessory_r")]:
        i = 23 if part == 100 else part
        parent = 23 if part == 100 else bones[i][1]
        pos = anchors[i]
        local = pos - anchors[parent] if parent in ids else pos
        prims = []
        current = (partition == part) & valid
        idx_v = np.unique(faces[current])
        node = dict(
            name=name,
            translation=floats(local),
            extras={"source_bone": i, "source_name": decode(bones[i][0]), "static": True},
        )
        if parent in ids:
            doc["nodes"][ids[parent]].setdefault("children", []).append(len(doc["nodes"]))
        ids[part] = len(doc["nodes"])
        doc["nodes"].append(node)
        for mid in np.unique(indices[current]):
            mask = current & (indices == mid)
            take, order = np.unique(faces[mask].ravel(), return_inverse=True)
            vertex = put(points[take] - pos, "VEC3")
            normal = put(normals[take], "VEC3")
            index = put(order.ravel(), "SCALAR")
            prims.append(
                dict(
                    attributes={"POSITION": vertex, "NORMAL": normal}, indices=index, material=slots[mid]
                )
            )
            total += len(take)
        node["mesh"] = len(doc["meshes"])
        doc["meshes"].append(dict(name=name, primitives=prims))
        info["parts"][name] = dict(
            source_bone=i,
            source_name=decode(bones[i][0]),
            parent=NAMES.get(parent),
            triangles=int(current.sum()),
            local_glb_m=floats(local),
            local_sim_m=sim(local),
            world_glb_m=floats(pos),
            world_sim_m=sim(pos),
            **bounds(points[idx_v]),
        )
    # Identify each rear rim by its vertices at maximum aft extent of the
    # corresponding visual nozzle material. This is not a thrust calibration.
    for i, side in ((5, "l"), (23, "r")):
        ring = points[np.unique(faces[(partition == i) & valid & (indices == 13)])]
        rim = ring[ring[:, 2] < ring[:, 2].min() + 0.001]
        p = 0.5 * (rim.min(0) + rim.max(0))
        info["main_outlets"][side] = dict(
            estimated=True,
            link=NAMES[i],
            world_glb_m=floats(p),
            local_glb_m=floats(p - anchors[i]),
            world_sim_m=sim(p),
            local_sim_m=sim(p - anchors[i]),
            radius_m=float(np.linalg.norm(rim[:, :2] - p[:2], axis=1).mean()),
        )
    info["glb_counts"] = dict(
        nodes=len(doc["nodes"]),
        vertices=total,
        triangles=int(valid.sum()),
        materials=len(doc["materials"]),
        animations=0,
        skins=0,
    )
    doc["buffers"].append(dict(byteLength=len(binary)))
    data = pad(
        json.dumps(doc, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode(), b" "
    )
    raw = struct.pack("<4sII", b"glTF", 2, 28 + len(data) + len(binary))
    raw += struct.pack("<I4s", len(data), b"JSON") + data
    raw += struct.pack("<I4s", len(binary), b"BIN\0") + binary
    info["glb_sha256"] = hashlib.sha256(raw).hexdigest()
    (HERE / "oggo-static.glb").write_bytes(raw)
    (HERE / "oggo-static.json").write_text(
        json.dumps(info, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(info["glb_counts"], info["glb_bounds"]["width_height_length_m"], info["glb_sha256"])


if __name__ == "__main__":
    build()
