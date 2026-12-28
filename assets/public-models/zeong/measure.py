"""Inspect the original, unmodified binary STL. No renderer or physics inputs are changed."""

import hashlib
import json
import struct
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components

ROOT = Path(__file__).resolve().parent
SHA = "35d10ae8164f662fdcecf973816f42b0438dc9cee5d95e3ae387659108c118ca"
STL = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attributes", "<u2")])


def read():
    data = (ROOT / "zeong.stl").read_bytes()
    if hashlib.sha256(data).hexdigest() != SHA:
        raise ValueError("These datum positions are specific to the unmodified 4744535 STL")
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + count * STL.itemsize:
        raise ValueError("Truncated STL")
    xyz = np.frombuffer(data, dtype=STL, offset=84)["v"].astype(float)
    if not np.isfinite(xyz).all():
        raise ValueError("Non-finite STL")
    return xyz


def inspect(tri):
    v, indexes = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
    faces = indexes.reshape(-1, 3)
    adjacency = csr_matrix(
        (np.ones(indexes.size), (faces.ravel(), np.roll(faces, 1, axis=1).ravel())),
        shape=(len(v), len(v)),
    )
    count, part = connected_components(adjacency, directed=False)
    part = part[faces[:, 0]]
    edge = np.sort(np.stack([faces.ravel(), np.roll(faces, 1, axis=1).ravel()], axis=1), axis=1)
    multiplicity = np.unique(edge, axis=0, return_counts=True)[1]
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    areas2 = np.linalg.norm(cross, axis=1)
    normal = cross / np.maximum(areas2[:, None], 1.0e-12)
    # The file came in with a small tilt. Estimate the normal of the flat lips
    # using the area-weighted normals of faces around the nozzle mouths.
    face = (
        (tri.mean(1)[:, 2] < 19)
        & (areas2 > 0.25)
        & (np.linalg.norm(normal - [0.0065, -0.106, -0.994], axis=1) < 0.001)
    )
    up = -cross[face].sum(0)
    up /= np.linalg.norm(up)
    forward = np.cross(up, [1, 0.021, -0.005])
    forward /= np.linalg.norm(forward)
    rotation = np.vstack([forward, np.cross(up, forward), up])
    aligned = v @ rotation.T
    # Each rim has an inner and outer octagon. Assign all 16 points per
    # opening, using separate height bands for primary and auxiliary rings.
    rims = []
    for level, seeds in [
        (6.53, [[2.56, 24.2], [2.55, -27.2]]),
        (6.90, [[-32, 36], [-50, 20], [-60, -1], [-50, -22], [-32, -39]]),
    ]:
        points = aligned[abs(aligned[:, 2] - level) < 0.02]
        if len(points) != 16 * len(seeds):
            raise ArithmeticError("Unexpected rim topology")
        cost = np.linalg.norm(points[:, None, :2] - np.array(seeds)[None, :, :], axis=2)
        rows, slots = linear_sum_assignment(np.repeat(cost, 16, axis=1))
        rims.extend(points[rows[slots // 16 == j]] for j in range(len(seeds)))
    centers = np.array([points.mean(0) for points in rims])
    radial = np.linalg.norm(np.asarray(rims) - centers[:, None], axis=2)
    if np.ptp(np.sort(radial, axis=1).reshape(7, 2, 8), axis=2).max() > 0.005:
        raise ArithmeticError("Rims deviate from concentric polygon pairs")
    scale = 17.3 / np.ptp(aligned[:, 2])
    # Use an XY-only translation fit to the nominal mechanical installation
    # points. Neither the original mesh nor the mechanical reference is altered.
    target = np.array(
        [[1.68, 2.1], [1.68, -2.1]] + [[-3.48 + 1.66 * t * t, 4.24 * t] for t in np.linspace(1, -1, 5)]
    )
    origin = np.r_[
        (centers[:, :2] - target / scale).mean(0),
        0.5 * (aligned[:, 2].min() + aligned[:, 2].max()),
    ]
    xyz = (aligned - origin) * scale
    ring_xyz = (centers - origin) * scale
    # A tentative per-triangle *visual* partition. The STL is welded through
    # the arm attachments, so no kinematic axes can be inferred from topology.
    x, y, z = xyz[faces].mean(1).T
    width = abs(y)
    boundary = np.interp(
        z,
        [-9, -5.6, -4, -2.5, -0.9, 1.0, 2.6, 5, 6.3],
        [8.0, 7.8, 7.0, 5.45, 4.25, 3.47, 3.2, 3.2, 6.8],
    )
    head = part == part[np.argmax(z)]
    arm = ~head & (width > boundary) & (z > -5.5)
    fore = arm & (z < 0.54 + 0.52 * (width - 6.0))
    labels = np.select([head, fore & (y > 0), fore, arm & (y > 0), arm], [1, 3, 5, 2, 4], default=0)
    labels[areas2 < 1.0e-6] = -1
    names = ["hull", "head", "upper_l", "fore_l", "upper_r", "fore_r"]
    return dict(
        source="zeong.stl",
        sha256=SHA,
        triangle_count=len(tri),
        exact_unique_vertices=len(v),
        raw_extents=np.ptp(v, axis=0).tolist(),
        connected_by_exact_vertex=int(count),
        triangles_per_component=np.bincount(part).tolist(),
        edges_incident_to_more_than_two_triangles=int((multiplicity > 2).sum()),
        zero_area=int((areas2 == 0).sum()),
        omitted_in_visual_partition=int((labels < 0).sum()),
        coordinate_system="X forward, Y left, Z up. meters = scale * (R @ source_position - origin)",
        scale=float(scale),
        R=rotation.tolist(),
        origin=origin.tolist(),
        extents_m=np.ptp(xyz, axis=0).tolist(),
        rim_center_m=ring_xyz.tolist(),
        rim_outer_radius_m=(scale * radial.max(1)).tolist(),
        rim_order="front_l, front_r, aft_4, aft_3, aft_2, aft_1, aft_0",
        partition="Approximate only. Labels follow original STL triangle order, -1 = omit.",
        names=names,
        counts=[int((labels == k).sum()) for k in range(len(names))],
        labels=labels.tolist(),
    )


if __name__ == "__main__":
    info = inspect(read())
    ids = info.pop("labels")
    pretty = json.dumps(info, indent=2, allow_nan=False)
    text = pretty[:-2] + ',\n  "labels": ' + json.dumps(ids, separators=(",", ":")) + "\n}\n"
    assert json.loads(text)["labels"] == ids
    (ROOT / "inspection.json").write_text(text, encoding="utf8")
    print(info["names"], info["counts"])
