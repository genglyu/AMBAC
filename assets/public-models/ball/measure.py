"""Rebuild local inspection data for the two original Ball STLs without editing them."""

import hashlib
import json
import struct
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

ROOT = Path(__file__).resolve().parent
SHA256 = {
    "01": "5de8c8f3a20519558e55723409994449ec74819b6faa37707240edc6da988c87",
    "02": "510174c9e72818270c115e4685a19e5f23c25390922571ec114f2503819dd404",
}
STL = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attributes", "<u2")])
# The gun and viewport face -Y in these STLs. The top mount is on +Z.
R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
HEIGHT_M = 12.8


def read(variant):
    data = (ROOT / variant / "ball.stl").read_bytes()
    if hashlib.sha256(data).hexdigest() != SHA256[variant]:
        raise ValueError(f"Ball {variant}: expected the original STL in its original face order")
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + count * STL.itemsize:
        raise ValueError("STL size disagrees with triangle count")
    tri = np.frombuffer(data, offset=84, dtype=STL)["v"].astype(float)
    if not np.isfinite(tri).all():
        raise ValueError("Invalid vertex")
    return tri


def shell(aligned):
    # Pick the original 15-degree parallels of the pod, avoiding interpolated
    # panel edges and surface details. Separate files have different translations.
    mid_y = (aligned[:, 1].max() + aligned[:, 1].min()) / 2
    seed = np.array([-151.66, mid_y, 235.97, 162.30])
    levels = np.arange(-30, 75, 15)
    z = seed[2] + seed[3] * np.sin(np.deg2rad(levels))
    on_row = np.abs(aligned[:, 2, None] - z) < 0.05
    radial = np.linalg.norm(aligned - seed[:3], axis=1)
    mask = on_row.any(axis=1) & (np.abs(radial - seed[3]) < 0.10)
    points = aligned[mask]
    if len(points) != 130 or not on_row[mask].any(axis=0).all():
        raise ValueError("Missing shell parallels")
    fit = least_squares(lambda a: np.linalg.norm(points - a[:3], axis=1) - a[3], seed)
    if not fit.success or abs(fit.fun).max() > 0.02:
        raise ValueError("Invalid shell fit")
    return fit.x[:3], fit.x[3], fit.fun, on_row[mask].sum(axis=0)


def components(faces, size):
    a = faces.ravel()
    b = np.roll(faces, 1, axis=1).ravel()
    graph = coo_matrix((np.ones(len(a)), (a, b)), shape=(size, size))
    ids = connected_components(graph, directed=False)[1][faces[:, 0]]
    return np.unique(ids, return_counts=True)[1]


def partition(aligned, faces, origin, scale):
    # In rotated STL units, both 24-point shoulder rings lie on X = -3.541.
    # Each four-corner elbow connection lies on X + Z = 352.898.
    # The wrist, claw and collar remain part of the forearm. The folded
    # lower brace belongs to the upper arm. No vertices or faces are edited.
    x, y, z = aligned[faces].mean(axis=1).T
    width = np.abs(y - origin[1])
    arm = (width > 90) & (width < 145) & (x > -3.54) & (z < 330)
    fore = arm & (x + z > 352.84)
    left = y > origin[1]
    labels = np.select([fore & left, fore, arm & left, arm], [2, 4, 1, 3], default=0)
    names = ["hull", "upper_l", "fore_l", "upper_r", "fore_r"]
    seams = {}
    joints = {
        (0, 1): ("shoulder_l", 24),
        (1, 2): ("elbow_l", 4),
        (0, 3): ("shoulder_r", 24),
        (3, 4): ("elbow_r", 4),
    }
    parts = [faces[labels == k] for k in range(len(names))]
    for i, part in enumerate(parts):
        if len(components(part, len(aligned))) != 1:
            raise ValueError(f"Disconnected group {names[i]}")
        for j in range(i):
            shared = aligned[np.intersect1d(parts[j], part)]
            name, count = joints.get((j, i), (None, 0))
            if len(shared) != count:
                raise ValueError(f"Unexpected boundary between {names[j]} and {names[i]}")
            if count:
                coord = shared[:, 0] if count == 24 else shared[:, 0] + shared[:, 2]
                if np.ptp(coord) > 0.01:
                    raise ValueError(f"Non-planar seam at {name}")
                seams[name] = (scale * (shared.mean(axis=0) - origin)).tolist()
    return names, labels, seams


def inspect(variant):
    tri = read(variant)
    v, flat = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
    faces = flat.reshape(-1, 3)
    edges = np.sort(np.column_stack((faces.ravel(), np.roll(faces, 1, axis=1).ravel())), axis=1)
    incidence = np.unique(edges, axis=0, return_counts=True)[1]
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    sizes = components(faces, len(v))
    aligned = v @ R.T
    origin, radius, residuals, rows = shell(aligned)
    scale = HEIGHT_M / np.ptp(aligned[:, 2])
    xyz = scale * (aligned - origin)
    matrix = scale * R
    offset = -scale * origin
    if not np.allclose(xyz, v @ matrix.T + offset, atol=1e-12, rtol=0):
        raise ValueError("Inconsistent affine transform")
    if variant == "01":
        names, labels, seams = partition(aligned, faces, origin, scale)
    else:
        names, labels, seams = ["hull"], np.zeros(len(faces), dtype=int), {}
    return dict(
        source="ball.stl",
        sha256=SHA256[variant],
        triangle_count=len(tri),
        exact_unique_vertices=len(v),
        raw_extents=np.ptp(v, axis=0).tolist(),
        connected_by_exact_vertex=len(sizes),
        triangles_per_component=sizes.tolist(),
        edges_incident_to_more_than_two_triangles=int((incidence > 2).sum()),
        boundary_edges=int((incidence == 1).sum()),
        zero_area=int((np.linalg.norm(cross, axis=1) == 0).sum()),
        omitted_in_visual_partition=0,
        coordinate_system="X forward, Y left, Z up. meters = scale * (R @ source_position - origin)",
        scale=float(scale),
        R=R.tolist(),
        origin=origin.tolist(),
        affine="meters = matrix @ source_position + offset",
        matrix=matrix.tolist(),
        offset=offset.tolist(),
        extents_m=np.ptp(xyz, axis=0).tolist(),
        nominal_height_m=HEIGHT_M,
        height_note=(
            "Each model is scaled separately to the full Z span of its static pose, "
            "including appendages. Different mounts and arm poses affect this scale."
        ),
        shell_center_raw=(R.T @ origin).tolist(),
        shell_radius_m=float(scale * radius),
        shell_sample_count=len(residuals),
        shell_points_by_latitude_deg=dict(zip(map(str, range(-30, 75, 15)), rows.tolist(), strict=True)),
        shell_radial_rms_m=float(scale * np.sqrt(np.mean(residuals**2))),
        seam_centers_m=seams,
        partition=(
            "Static reference only. Labels follow original STL triangle order. "
            "Seams are visual boundaries, not mechanical joint axes."
            if seams
            else "Unsplit static reference. All original STL triangles belong to hull."
        ),
        names=names,
        counts=np.bincount(labels).tolist(),
        labels=labels.tolist(),
    )


if __name__ == "__main__":
    for variant in SHA256:
        info = inspect(variant)
        labels = info.pop("labels")
        pretty = json.dumps(info, indent=2, allow_nan=False)
        text = pretty[:-2] + ',\n  "labels": ' + json.dumps(labels, separators=(",", ":")) + "\n}\n"
        if json.loads(text) != dict(info, labels=labels):
            raise ValueError("Inspection JSON did not round-trip")
        (ROOT / variant / "inspection.json").write_text(text, encoding="utf8")
        print(variant, info["counts"], info["extents_m"], info["shell_center_raw"])
