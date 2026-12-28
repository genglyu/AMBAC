"""Register rim, sole and supplemental attitude jets. All axes are reactions."""

import numpy as np

from .common import AUX_N, LEG_N, MAIN_N, Jet, unit
from .rig import anchors, register


def array(key, chunks, rings):
    roots = anchors(key)
    jets = []

    def place(name, link, group, x, n, cap, mount, source):
        jets.append(
            Jet(
                name,
                link,
                group,
                (np.array(x) - roots[link]).tolist(),
                unit(n).tolist(),
                cap,
                mount,
                source,
            )
        )

    for r in sorted(rings, key=lambda p: (p["link"] != "hull", p["name"])):
        main = r["link"] == "hull"
        place(
            r["name"],
            r["link"],
            "main" if main else "calf",
            r["center"],
            r["axis"],
            MAIN_N if main else LEG_N / 3,
            r["link"] if not main else r["name"],
            "rim",
        )
    for side, d in zip(("l", "r"), (1, -1), strict=True):
        foot = "foot_" + side
        if key == "rx78":
            # Material cues are not independent proof of a nozzle. Assume the
            # four large circular marks per sole are outlets. The two small
            # rear marks are not counted. The UV plane is at y = 0.
            for i, (extra, z) in enumerate([(-1.46, 2.95), (1.46, 2.95), (0, 1.47), (0, -0.39)]):
                x = register(key, [d * (3.2 + extra), -0.025, z])
                place(f"sole{i + 1}_{side}", foot, "sole", x, [0, 0, 1], LEG_N / 4, foot, "texture")
        else:
            # Retrofit sockets, excluded from the nominal Zaku. Share the
            # same leg budget with the actual calf outlets in that variant.
            for i, z in enumerate([1.4, -0.73]):
                a = np.arctan2(-0.411, 0.912) if d < 0 else 0.0
                x = roots[foot] + [z * np.cos(a), z * np.sin(a), -1.10]
                place(f"kit{i + 1}_{side}", foot, "kit", x, [0, 0, 1], LEG_N / 4, foot, "option")

    # Explicit extra attitude-control ports. Seat them on the outer surface
    # near a design station rather than inside the link's bounding box.
    def port(name, link, station, exhaust):
        n = unit(exhaust)
        station = np.array(station)
        # Intersect the projected triangles, not just nearby vertices. This
        # matters for the long, nearly flat polygons on the RX waist.
        hits = []
        pts = []
        for (k, _), surface in chunks.items():
            if k != link:
                continue
            v = surface.p
            pts.append(v)
            p = v[:, n == 0] - station[n == 0]
            tri = surface.faces
            a, b, c = p[tri[:, 0]], p[tri[:, 1]], p[tri[:, 2]]
            b = b - a
            c = c - a
            det = b[:, 0] * c[:, 1] - b[:, 1] * c[:, 0]
            det[np.abs(det) < 1.0e-13] = np.nan
            u = (a[:, 1] * c[:, 0] - a[:, 0] * c[:, 1]) / det
            w = (a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) / det
            ok = (u >= -1e-9) & (w >= -1.0e-9) & (u + w <= 1.0 + 1.0e-9)
            if ok.any():
                proj = v[tri[ok]] @ n
                hits.append(
                    np.max(proj[:, 0] * (1 - u[ok] - w[ok]) + proj[:, 1] * u[ok] + proj[:, 2] * w[ok])
                )
        v = np.vstack(pts)
        sep = np.linalg.norm((v - station)[:, n == 0], axis=1)
        if not hits:
            pick = v[np.argmin(sep)]
            station = pick
            sep = np.linalg.norm((v - station)[:, n == 0], axis=1)
        if np.any(sep < 0.14):
            hits.append((v[sep < 0.14] @ n).max())
        target = station + n * (max(hits) - np.dot(station, n) + 0.105)
        place("rcs_" + name, link, "rcs", target, -n, AUX_N, link, "aux")

    z = key == "zaku"
    for side, d in zip(("l", "r"), (1, -1), strict=True):
        for name, p, axis in [
            ("chest", [0, (0.41 if z else 0.84) * d, 3.37], [1, 0, 0]),
            ("pack", [0, 0.78 * d, 3.62], [-1, 0, 0]),
            ("dorsal", [-2.1 if z else -1.74, 0.78 * d, 4.7], [0, 0, 1]),
            ("waist", [0, d * 1.8, 2.45], [0, d, 0]),
        ]:
            port(name + "_" + side, "hull", p, axis)
        upper = "upper_" + side
        # Attitude outlets on the side of the shoulder and upper armour.
        for name, p, axis in [
            ("side", [0.08 if z else -0.46, 3 * d, 4.65], [0, d, 0]),
            ("cap", [0.05 if z else -0.777, (4.0 if z else 3.32) * d, 5.55], [0, 0, 1]),
        ]:
            port(name + "_" + side, upper, p, axis)
        shin = "shin_" + side
        knee = roots[shin]
        ankle = roots["foot_" + side]
        for name, axis in [
            ("knee", [1, 0, 0]),
            ("heel", [-1, 0, 0]),
            ("outside", [0, d, 0]),
        ]:
            port(name + "_" + side, shin, 0.48 * knee + 0.52 * ankle, axis)
        foot = "foot_" + side
        for name, v, axis in [
            ("front", 1.25, [1, 0, 0]),
            ("rear", -0.6, [-1, 0, 0]),
            ("base", 0.2, [0, 0, -1]),
        ]:
            port(name + "_" + side, foot, ankle + [v, 0, -0.69], axis)
    # An exhaust facing down from the pelvis has a clear path between spread legs.
    port("pelvis", "hull", [0.0, 0.0, -1.5], [0, 0, -1])
    return jets
