"""Construct rigid leaves from the RX skin and Zaku material batches.

The high resolution Zaku spans several indexed buffers. A weld is used only
for labeling connected components. Geometry and all UV seams are retained.
"""

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from .asset import Source, Surface
from .rig import PIVOTS, register, unit


def rx_bone(i):
    if 14 <= i <= 32:
        return "upper_l" if i in (14, 15, 32) else "fore_l"
    if 33 <= i <= 51:
        return "upper_r" if i in (33, 34, 51) else "fore_r"
    # Skirt nodes 56–59 and 63–65 are siblings of the thighs in the source.
    # Keep them with the pelvis so they do not swing across the hip midline.
    if i in (53, 54, 55):
        return {54: "shin_r", 55: "foot_r"}.get(i, "thigh_r")
    if i in (60, 61, 62):
        return {61: "shin_l", 62: "foot_l"}.get(i, "thigh_l")
    if 66 <= i <= 70:
        return "detached"
    return "hull"


def components(surfaces):
    points = np.vstack([s.p for s in surfaces])
    offset = np.cumsum([0] + [len(p.p) for p in surfaces[:-1]])
    faces = np.concatenate([s.faces + k for s, k in zip(surfaces, offset, strict=True)])
    # The integer sort keys have 22 bits per axis. Validate the local source.
    t = np.rint((points + 48) * 10000).astype("int64")
    if t.min() < 0 or t.max() >= (1 << 21):
        raise ValueError("Check source scale")
    key = (t[:, 0] << 44) + (t[:, 1] << 22) + t[:, 2]
    _, vmap = np.unique(key, return_inverse=True)
    w = vmap[faces].T
    matrix = coo_matrix(
        (np.ones(3 * w.shape[1], np.int8), (w.ravel(), np.roll(w, -1, axis=0).ravel())),
        shape=(len(_),) * 2,
    )
    count, ids = connected_components(matrix, directed=False)
    nodes = ids[vmap]
    bins = np.bincount(nodes)
    mat = np.repeat([s.material for s in surfaces], [len(s.p) for s in surfaces])
    votes = np.zeros((count, 14), int)
    np.add.at(votes, (nodes, mat), 1)
    means = np.stack([np.bincount(nodes, weights=x) / bins for x in points.T], axis=1)
    return nodes, means, votes.argmax(1), bins


def zaku_part(i, v, m):
    x, y, z = v
    s = "l" if x > 0 else "r"
    if i in (352, 796):
        return "shin_" + s
    if m == 7 or (z > 19 and y > 78 and x < 0):
        return "fore_r"
    if i in (145, 893, 2, 1212, 138, 931):
        return "thigh_" + s
    if i in (343, 727):
        return "fore_" + s
    if i in (179, 895, 201, 869):
        return "shin_" + s
    if y < 10.8:
        return "foot_" + s
    if y < 46.6:
        return "shin_" + s
    if x > 24 and y < 76.7:
        return "fore_l"
    if x > 19.35 and y >= 76.7:
        return "upper_l"
    if x < -19.25 and y > 77.5:
        if (z > 18.7 or (z > 14.9 and y > 87.4)) and x > -32.0:
            return "fore_r"
        return "upper_r"
    if y < 62.5 or (abs(x) > 9 and y < 73 and abs(z) < 8):
        return "thigh_" + s
    return "hull"


def join(group):
    if len(group) == 1:
        return group[0]
    v, n, uv = [np.concatenate([getattr(s, k) for s in group]) for k in ("p", "n", "uv")]
    lab = np.concatenate([s.labels for s in group])
    offset = np.cumsum([0] + [len(s.p) for s in group[:-1]])
    f = np.vstack([s.faces + i for i, s in zip(offset, group, strict=True)])
    return Surface(v, n, uv, f.astype("u4"), group[0].material, lab)


def fit_zaku(points, normals):
    # Estimate the symmetry axis from the covariance of face normals, then
    # refit it to the circular lip on the aft side. This covers both rim radii.
    x = np.unique(points.round(5), axis=0)
    n = np.linalg.eigh(normals.T @ normals)[1][:, -1]
    n *= np.sign(n[2])
    t = x @ n
    ring = x[t < t.min() + np.ptp(t) * 0.028]
    n = np.linalg.svd(ring - ring.mean(0), full_matrices=False)[2][-1]
    n *= np.sign(n[2])
    t = x @ n
    ring = x[t < t.min() + np.ptp(t) * 0.006]
    return ring, n


def mounts(key, surfaces, ids):
    p = np.vstack([s.p for s in surfaces])
    n = np.vstack([s.n for s in surfaces])
    res = []
    for side, d, parts in (("l", 1, [8, 215, 399, 569]), ("r", -1, [1348, 1222, 1005, 794])):
        if key == "rx78":
            x = p[(ids == 10) & (d * p[:, 0] > 0) & (p[:, 2] < -4.4) & (p[:, 1] < 34)]
            a = np.array([0, np.cos(np.pi / 6), 0.5])
            r = np.unique(x[x @ a < np.min(x @ a) + 0.03].round(4), axis=0)
            M = np.linalg.svd(r - r.mean(0), full_matrices=False)[2][-1]
            M *= np.sign(M[2])
            rings = [(r, M)]
        else:
            rings = [fit_zaku(p[ids == i], n[ids == i]) for i in parts]
        for j, (r, a) in enumerate(rings):
            pts = register(key, r)
            x = pts.mean(0)
            axis = unit(a[[2, 0, 1]])
            if len(pts) < 10 or np.ptp(pts @ axis) > 0.005:
                raise ValueError("Nozzle lip did not fit")
            res.append(
                dict(
                    name=("main" if j == 0 else "calf" + str(j)) + "_" + side,
                    link="hull" if j == 0 else "shin_" + side,
                    source="rim",
                    center=x.tolist(),
                    axis=axis.tolist(),
                    num_points=len(pts),
                    depth_m=float(np.ptp(pts @ axis)),
                    radius_m=float(np.max(np.linalg.norm(pts - x, axis=1))),
                )
            )
    return res


def split(key):
    src = Source(key)
    surfaces = list(src.surfaces())
    grouped = {}
    assignment = []
    if key == "zaku":
        ids, v, m, b = components(surfaces)
        if len(v) != 1605:
            raise ValueError("Unexpected Zaku topology")
        labels = [zaku_part(i, center, c) for i, (center, c) in enumerate(zip(v, m, strict=True))]
        assignment = [
            dict(
                component=i,
                link=link,
                vertices=int(b[i]),
                material=int(m[i]),
                center=register(key, v[i]).tolist(),
            )
            for i, link in enumerate(labels)
        ]
    else:
        ids = np.concatenate([p.labels for p in surfaces])
        labels = [rx_bone(i) for i in range(71)]
        assignment = [
            dict(source_node=i, link=labels[i], vertices=int((ids == i).sum())) for i in range(6, 71)
        ]
    rings = mounts(key, surfaces, ids)
    names = ["hull", *PIVOTS[key], "detached"]
    mapping = np.array([names.index(l) for l in labels])
    start = 0
    count = removed = mixed = 0
    for s in surfaces:
        s.labels = ids[start : start + len(s.p)]
        start += len(s.p)
        count += len(s.faces)
        a, b, c = mapping[s.labels[s.faces]].T
        mixed += int(((a != b) | (b != c)).sum())
        # Reduce the old skin to one mechanical link per triangle.
        tags = np.where(b == c, b, a)
        s.p = register(key, s.p)
        s.n = s.n[:, [2, 0, 1]]
        for i in np.unique(tags):
            if names[i] == "detached":
                removed += int((tags == i).sum())
                continue
            grouped.setdefault((names[i], s.material), []).append(s.subset(tags == i))
    chunks = {k: join(v) for k, v in grouped.items()}
    stats = dict(
        triangles=count,
        detached=removed,
        mixed_faces=mixed,
        bound=sum(len(p.faces) for p in chunks.values()),
        objects=len(assignment),
    )
    if count != stats["bound"] + removed:
        raise AssertionError("Lost triangles")
    return src, chunks, rings, assignment, stats
