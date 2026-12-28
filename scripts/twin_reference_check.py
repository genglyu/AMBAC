"""Optional independent static file QA. Requires yourdfpy, trimesh and rtree."""

import json

import numpy as np
import trimesh
import yourdfpy

if __package__:
    from .twin_landmarks import KEYS, PUBLIC, RESULTS, measure, sha
else:
    from twin_landmarks import KEYS, PUBLIC, RESULTS, measure, sha


def samples(tri):
    pts = np.unique(tri.reshape(-1, 3), axis=0)
    edges = np.unique(((tri + np.roll(tri, 1, axis=1)) / 2).reshape(-1, 3), axis=0)
    return np.vstack([pts, edges, tri.mean(axis=1)])


def offsets(tri, other):
    mesh = trimesh.Trimesh(
        vertices=other.reshape(-1, 3), faces=np.arange(other.size // 3).reshape(-1, 3), process=False
    )
    points = samples(tri)
    tree = trimesh.proximity.ProximityQuery(mesh)
    return np.concatenate(
        [tree.on_surface(block)[1] for block in np.array_split(points, 1 + len(points) // 1024)]
    )


def audit(key, *, aligned=False):
    folder = PUBLIC / "study" / ("ball_aligned" if aligned else key)
    meta = json.loads((folder / "rig.json").read_text())
    data = folder / (key + ".glb")
    assert sha(data.read_bytes()) == meta["glb_sha256"]
    robot = yourdfpy.URDF.load(str(folder / (key + "_visual.urdf")))
    visual = trimesh.load_scene(data, process=False)
    assert robot.validate() and robot.num_dofs == 6
    assert len(robot.scene.geometry) == len(visual.geometry)
    assert sum(len(g.faces) for g in visual.geometry.values()) == meta["triangles"]
    np.testing.assert_allclose(visual.bounds[:, [2, 0, 1]], meta["bounds_m"], atol=1e-6, rtol=0)
    np.testing.assert_allclose(robot.scene.bounds, meta["bounds_m"], atol=1e-6, rtol=0)
    errors = []
    for name, p in meta["pivots_m"].items():
        errors.extend(
            [
                np.linalg.norm(robot.get_transform(name)[:3, 3] - p),
                np.linalg.norm(visual.graph[name][0][[2, 0, 1], 3] - p),
            ]
        )
    for port, mark in meta["visual_bells"].items():
        name = "jet_" + port
        transform = robot.get_transform(name)
        np.testing.assert_allclose(transform[:3, 2], mark["axis"], atol=1e-7)
        np.testing.assert_allclose(visual.graph[name][0][[2, 0, 1], 1], mark["axis"], atol=1e-7)
        errors.extend(
            [
                np.linalg.norm(transform[:3, 3] - mark["position_m"]),
                np.linalg.norm(visual.graph[name][0][[2, 0, 1], 3] - mark["position_m"]),
            ]
        )
    assert max(errors) < 1.0e-6
    if aligned:
        if __package__:
            from .twin_reference import fitted_ball
        else:
            from twin_reference import fitted_ball
        original = fitted_ball()[1]
        assert abs(meta["extent_m"][2] - 12.8) < 1.0e-6
        reg = meta["registration"]
        assert abs(reg["original_shell_diameter_m"] * reg["body_scale"] - 5.94) < 1.0e-8
        assert reg["added_faces"] == 240
        vertices = np.unique(
            np.concatenate(
                [g.vertices for n, g in robot.scene.geometry.items() if n.startswith("hull_")]
            ),
            axis=0,
        )
        mask = abs(np.linalg.norm(vertices, axis=1) - 2.97) < 0.0005
        assert mask.sum() >= reg["shell_samples"] == 130
        assert reg["max_radial_error_m"] < 0.0005
    else:
        original = measure(key)[1]
    stats = {}
    total = 0
    for n, t in original.items():
        src = robot.scene.geometry
        # Query geometry in the coordinate frame of the corresponding link.
        t = t - meta["pivots_m"][n]
        compact = np.concatenate([g.triangles for label, g in src.items() if label.startswith(n + "_")])
        assert len(compact) == meta["triangles_by_part"][n]
        total += len(compact)
        d1 = offsets(t, compact)
        d2 = offsets(compact, t)
        stats[n] = dict(
            source_samples=len(d1),
            reduced_samples=len(d2),
            source_to_reduced_max_m=float(d1.max()),
            reduced_to_source_max_m=float(d2.max()),
            sampled_p99_m=float(np.percentile(np.r_[d1, d2], 99)),
        )
    assert total == meta["triangles"]
    maximum = max(
        max(row["source_to_reduced_max_m"], row["reduced_to_source_max_m"]) for row in stats.values()
    )
    print(key, total, "max distance on samples", maximum, flush=True)
    return dict(
        sha256=meta["glb_sha256"],
        dofs=robot.num_dofs,
        anchor_error_m=max(errors),
        max_sample_error_m=maximum,
        sampling="All distinct vertices, edge midpoints and face centroids, each direction within corresponding rigid part. Not a continuous bound.",
        parts=stats,
    )


if __name__ == "__main__":
    records = {k: audit(k) for k in KEYS}
    (RESULTS / "references/ball-aligned-check.json").write_text(
        json.dumps(audit("ball", aligned=True), indent=2, allow_nan=False) + "\n"
    )
    (RESULTS / "references/geometry-check.json").write_text(
        json.dumps(records, indent=2, allow_nan=False) + "\n"
    )
