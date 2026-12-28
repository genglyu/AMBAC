"""Static, source-specific measurements. Never use mass properties from a visual mesh.

The three non-humanoid inputs are optional local files. The numerical study
only needs the short, non-mesh table in results/twin/references/landmarks.json.
"""

import hashlib
import json
import struct
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PUBLIC = ROOT / "assets/public-models"
RESULTS = ROOT / "results/twin"
NUMERIC = RESULTS / "mobility/morphologies"
KEYS = ("ball", "zeong", "oggo")
LABELS = dict(ball="RB-79 铁球", zeong="MSN-02 吉翁号", oggo="MP-02A 食人魔")
SOURCES = dict(
    ball=dict(
        author="Fab Delalune (usagi3)",
        url="https://www.thingiverse.com/thing:5290823",
        archive="https://archive.org/details/thingiverse-5290823",
        notice="CC BY 4.0 according to archive. Earlier SketchUp source unattributed. Local study only.",
        spec="https://manual.bandai-hobby.net/pdf/424.pdf#page=1",
    ),
    zeong=dict(
        author="Melvyn ROLLAND (melmaking) / กฤษณ์ แย้มสระโส",
        url="https://www.thingiverse.com/thing:4744535",
        archive="https://archive.org/details/thingiverse-4744535",
        notice="CC BY 4.0 according to archive. Upstream 3D Warehouse terms unresolved. Local study only.",
        spec="https://manual.bandai-hobby.net/pdf/222.pdf#page=2",
    ),
    oggo=dict(
        author="ハイドボンブ（ミ・クベP）",
        url="https://bowlroll.net/file/7609",
        archive="https://archive.org/details/ma-05-ad-big-rang-and-oggo-MMD",
        notice="Author permits modification and sharing modified models. Do not redistribute unchanged source.",
        spec="https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_10.jpg",
    ),
)


def sha(blob):
    return hashlib.sha256(blob).hexdigest()


def vec(x):
    return np.round(np.asarray(x, float), 8).tolist()


def load_stl(key):
    folder = PUBLIC / ("ball/01" if key == "ball" else key)
    info = json.loads((folder / "inspection.json").read_text())
    raw = (folder / info["source"]).read_bytes()
    if sha(raw) != info["sha256"]:
        raise ValueError("Reinspect source before applying labels")
    stl = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    tri = np.frombuffer(raw, dtype=stl, offset=84)["v"]
    labels = np.asarray(info["labels"])
    if len(tri) != len(labels) or len(tri) != info["triangle_count"]:
        raise ValueError("Labelling mismatch")
    tri = info["scale"] * (tri @ np.asarray(info["R"]).T - info["origin"])
    parts = {n: tri[labels == i] for i, n in enumerate(info["names"])}
    return info, parts, len(raw)


def stl_pivots(parts):
    # Compare exact vertices across the supplied partitions. This measures
    # visual seams, not bearings whose actual location is unknown.
    vs = {k: set(map(tuple, t.reshape(-1, 3))) for k, t in parts.items()}
    anchors = dict(hull=[0.0, 0.0, 0.0])
    seams = {}
    for s in ("l", "r"):
        upper = "upper_" + s
        fore = "fore_" + s
        bearing = "pitch_bearing_" + s
        for name, points in [(upper, vs["hull"] & vs[upper]), (fore, vs[upper] & vs[fore])]:
            if not points:
                raise ValueError("Missing visual seam")
            anchors[name] = vec(np.mean(sorted(points), axis=0))
            seams[name] = len(points)
        anchors[bearing] = anchors[upper]
    if "head" in parts:
        v = np.unique(parts["head"].reshape(-1, 3), axis=0)
        anchors["head"] = vec(np.median(v[v[:, 2] < v[:, 2].min() + 0.4], axis=0))
    return anchors, seams


def ball_bells(tri):
    # Fit the two most aft flared bells. Each outer ring is a regular 24-gon.
    # The centreline is the inward normal, i.e. *reaction*, not exhaust.
    vertices = np.unique(tri.reshape(-1, 3), axis=0)
    n0 = np.array([0.723, 0, 0.691])
    n0 /= np.linalg.norm(n0)
    bells = {}
    for s, sign in (("l", 1), ("r", -1)):
        delta = vertices - [-5.172, sign * 2.047, -2.148]
        theta = np.rad2deg(np.arctan2(delta[:, 1], delta @ [-0.691, 0, 0.723]))
        # Exclude the extra side-wall intersection near ±42.4° on each lip.
        regular = abs((theta + 7.5) % 15 - 7.5) < 0.2
        lip = vertices[
            regular & (abs(delta @ n0) < 0.003) & (abs(np.linalg.norm(delta, axis=1) - 0.675) < 0.003)
        ]
        if len(lip) != 24:
            raise ArithmeticError(("RB-79 lip", len(lip)))
        center = lip.mean(0)
        _, _, vt = np.linalg.svd(lip - center, full_matrices=False)
        n = vt[-1] * np.sign(vt[-1] @ n0)
        radii = np.linalg.norm(lip - center, axis=1)
        if np.ptp(radii) > 0.001 or np.max(np.abs((lip - center) @ n)) > 0.001:
            raise ArithmeticError("Bell fit")
        bells["back_" + s] = dict(
            position_m=vec(center),
            axis=vec(n),
            ring_vertices=len(lip),
            outer_radius_m=float(radii.mean()),
            cant_from_vertical_deg=float(np.rad2deg(np.arccos(n[2]))),
            max_plane_residual_m=float(abs((lip - center) @ n).max()),
            link="hull",
        )
    return bells


def load_oggo(spec):
    folder = PUBLIC / "oggo"
    src = json.loads((folder / "oggo-static.json").read_text())
    raw = (folder / "oggo-static.glb").read_bytes()
    if sha(raw) != src["glb_sha256"]:
        raise ValueError("Rebuild PMD extraction first")
    size = struct.unpack_from("<I", raw, 12)[0]
    gl = json.loads(raw[20 : 20 + size])
    binary = raw[28 + size :]

    def array(i):
        a = gl["accessors"][i]
        b = gl["bufferViews"][a["bufferView"]]
        dt = {5126: "<f4", 5123: "<u2"}[a["componentType"]]
        return np.frombuffer(
            binary,
            dtype=dt,
            offset=b["byteOffset"],
            count=a["count"] * (3 if a["type"] == "VEC3" else 1),
        )

    orig = src["glb_bounds"]["width_height_length_m"]
    # Keep the original, uniformly scaled companion GLB. This second copy
    # is an explicit envelope fit, including the folded arms and stock load.
    factors = (
        np.array([spec[k + "_m"] for k in ("length", "width", "height")]) / np.array(orig)[[2, 0, 1]]
    )
    centers = {n: np.array(g["world_sim_m"]) for n, g in src["parts"].items()}
    aliases = {"hull": "hull", "head": "head", "accessory_r": "accessory_r"}
    pivots = {n: vec(centers[n] * factors) for n in aliases}
    for s in ("l", "r"):
        for n in ("drum", "upper", "fore"):
            name = n + "_" + s
            pivots[name] = vec(centers[("elbow_" + s) if n == "fore" else name] * factors)
            links = {
                "drum": ["drum", "shoulder"],
                "upper": ["upper"],
                "fore": ["elbow", "fore", "piston", "hand", "thumb1", "thumb2", "finger1", "finger2"],
            }
            for source in links[n]:
                aliases[source + "_" + s] = name
    parts = {}
    colors = {}
    for node in gl["nodes"]:
        source = node["name"]
        name = aliases[source]
        for p in gl["meshes"][node["mesh"]]["primitives"]:
            v = array(p["attributes"]["POSITION"]).reshape(-1, 3)[:, [2, 0, 1]]
            t = (v + centers[source])[array(p["indices"]).reshape(-1, 3)] * factors
            parts.setdefault(name, []).append(t)
            colors.setdefault(name, []).append(np.full(len(t), p["material"], int))
    bells = {}
    for s, g in src["main_outlets"].items():
        bells["pod_" + s] = dict(
            position_m=vec(np.array(g["world_sim_m"]) * factors),
            axis=[1.0, 0.0, 0.0],
            link="drum_" + s,
            uniform_position_m=g["world_sim_m"],
            axis_assumption="parallel to body X in neutral",
        )
    return (
        {n: np.concatenate(g) for n, g in parts.items()},
        {n: np.concatenate(g) for n, g in colors.items()},
        dict(
            source_sha256=src["source_sha256"],
            source_bytes=src["source_counts"].get("bytes", 686817),
            source_triangles=src["source_counts"]["triangles"],
            pivots_m=pivots,
            visual_bells=bells,
            nominal_fit_xyz=vec(factors),
            uniform_extent_m=vec(np.array(orig)[[2, 0, 1]]),
            fit="Width preserved. Folded rest envelope fitted on X and Z. Both views retained.",
            gross_scale_m=src["remap"]["metres_per_source_unit"],
        ),
    )


def measure(key):
    rig = json.loads((NUMERIC / key / "rig.json").read_text())
    spec = rig["spec"]
    if key == "oggo":
        parts, colors, info = load_oggo(spec)
    else:
        src, parts, nbytes = load_stl(key)
        pivots, seams = stl_pivots(parts)
        colors = None
        if key == "ball":
            bells = ball_bells(parts["hull"])
        else:
            bells = {
                name: dict(
                    position_m=pos,
                    outer_radius_m=radius,
                    axis=[0.0, 0.0, 1.0],
                    link="hull",
                    ring_vertices=16,
                    axis_assumption="vertical after levelling lips",
                )
                for name, pos, radius in zip(
                    src["rim_order"].split(", "),
                    src["rim_center_m"],
                    src["rim_outer_radius_m"],
                    strict=True,
                )
            }
        info = dict(
            source_sha256=src["sha256"],
            source_bytes=nbytes,
            source_triangles=src["triangle_count"],
            pivots_m=pivots,
            seam_vertices=seams,
            visual_bells=bells,
            nominal_fit_xyz=[1.0, 1.0, 1.0],
            uniform_extent_m=src["extents_m"],
            fit="Uniform full Z span in original pose including appendages.",
            gross_scale_m=src["scale"],
        )
    v = np.concatenate(list(parts.values())).reshape(-1, 3)
    extent = np.ptp(v, axis=0)
    for k, a in zip(("length", "width", "height"), extent, strict=True):
        target = spec[k + "_m"]
        if target is not None and abs(a - target) > 2e-5:
            raise ArithmeticError((key, k, a, target))
    info.update(
        name=LABELS[key],
        source=SOURCES[key],
        frame="SI. X forward, Y left, Z up. Static visual pose.",
        extent_m=vec(extent),
        bounds_m=[vec(v.min(0)), vec(v.max(0))],
        input_visible_triangles=int(len(v) // 3),
    )
    return info, parts, colors, rig


if __name__ == "__main__":
    out = RESULTS / "references/landmarks.json"
    entries = {key: measure(key)[0] for key in KEYS}
    out.write_text(json.dumps(entries, indent=2, ensure_ascii=False, allow_nan=False) + "\n")
    for key, info in entries.items():
        print(key, info["extent_m"], len(info["visual_bells"]))
