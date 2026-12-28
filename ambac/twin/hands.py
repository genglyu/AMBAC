"""Hand skeleton and equipment sockets of the user-supplied RX shell.

A visual rig only. Finger vertices around the knuckles share faces between
bones, so the GLB uses the original per-vertex partition, even at seams.
"""

from functools import lru_cache

import numpy as np
from scipy.spatial.transform import Rotation

from . import OUT
from .asset import Source
from .binder import rx_bone
from .common import D2R, SIDES, Jet, Joint, articulated, fk
from .rig import appearance, joints, register

GEAR = OUT / "rx78" / "gear"
DIGITS = ("index", "middle", "ring", "little")
# In the registered +X forward, +Y left, +Z up frame. The zero wrist
# matches the artist's open hand. Equipment axes are registered to this pose.
SOCKET = {
    "shield": np.array([-0.341, 2.441, -1.325]),
    "rifle": np.array([-0.341, -2.435, -1.330]),
}
HANDLE = {
    "shield": np.array([-0.341, 12.1845, -1.3225]),
    "rifle": np.array([-0.606, -12.163, -1.222]),
}
TILT = {"shield": 0.0, "rifle": -11.45}
# Bind origins of the two additional rigid attachments, in the zero pose.
CENTRES = {
    "shield": SOCKET["shield"] + [0, 1.966, 2.68],
    "rifle": SOCKET["rifle"] + [1.96, 0, -2.35],
}
OPEN = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 67.0, -28.0, 8.0)
GRIP = {
    "l": (
        0,
        0,
        0,
        54.3,
        71.4,
        77.2,
        54.3,
        71.4,
        77.2,
        54.3,
        71.4,
        77.2,
        54.3,
        71.4,
        77.2,
        64.3,
        -11.6,
        74.7,
    ),
    "r": (
        0,
        0,
        0,
        53.4,
        68.8,
        78.3,
        53.4,
        69.7,
        76.4,
        53.5,
        69.6,
        76.4,
        50.7,
        70.9,
        76.5,
        41.2,
        -32.0,
        74.1,
    ),
}


@lru_cache(maxsize=1)
def skeleton():
    from .payload import articulated_elbow

    rows = list(articulated_elbow(joints("rx78")))
    base = {k: p for k, (p, _) in fk(rows, np.zeros(len(rows))).items()}
    for s, d in zip(SIDES, (1, -1), strict=True):

        def hinge(name, parent, link, pivot, axis, lo, hi, cap=8500, speed=300, side=s):
            origin = np.array(pivot) - base[parent]
            base[link] = np.array(pivot)
            rows.append(
                Joint(name + "_" + side, parent, link, origin.tolist(), axis, [lo, hi], cap, speed * D2R)
            )

        w = [-0.3415, d * 2.647, -0.458]
        palm = "palm_" + s
        hinge("wrist_roll", "fore_" + s, "wrist_roll_" + s, w, [0, 0, d], -92, 92, 130000, 145)
        hinge("wrist_pitch", "wrist_roll_" + s, "wrist_pitch_" + s, w, [0, -1, 0], -50, 55, 115000, 136)
        hinge("wrist_out", "wrist_pitch_" + s, palm, w, [d, 0, 0], -34, 34, 110000, 130)
        for i, name in enumerate(DIGITS):
            parent = palm
            for j, (typ, h) in enumerate(
                zip(("mcp", "pip", "dip"), (-1.541, -1.856, -2.202), strict=True)
            ):
                link = f"{name}_{j + 1}_{s}"
                hinge(
                    name + "_" + typ,
                    parent,
                    link,
                    [0.0015 - 0.2277 * i, d * 2.700, h],
                    [-d, 0, 0],
                    -5,
                    [96, 112, 86][j],
                )
                parent = link
        thumb = [0.1135, d * 2.446, -0.729]
        hinge("thumb_oppose", palm, "thumb_base_" + s, thumb, [0, 0, -d], -12, 112)
        hinge("thumb_mcp", "thumb_base_" + s, "thumb_1_" + s, thumb, [0, 1, 0], -55, 65)
        hinge("thumb_ip", "thumb_1_" + s, "thumb_2_" + s, [0.420, d * 2.446, -1.035], [0, 1, 0], -6, 98)
    return tuple(rows)


def attachments():
    bind = fk(skeleton(), np.zeros(len(skeleton())))
    return {
        name: (k, (CENTRES[name] - bind[k][0]).tolist())
        for name, k in (("shield", "palm_l"), ("rifle", "palm_r"))
    }


def vertices():
    links = [rx_bone(i) for i in range(71)]
    for s, first in zip(SIDES, (17, 36), strict=True):
        links[first] = "palm_" + s
        for j, name in enumerate((*DIGITS, "thumb")):
            for i in range(2 if name == "thumb" else 3):
                links[first + 1 + 3 * j + i] = f"{name}_{i + 1}_{s}"
    links[66:68] = ["shield", "rifle"]
    return links


def geometry():
    """Retain all source triangles for body, left shield and right rifle."""
    src = Source("rx78")
    links = vertices()
    chunks = {}
    for surface in src.surfaces():
        labels = surface.labels
        surface.p = register("rx78", surface.p)
        surface.n = surface.n[:, [2, 0, 1]]
        for i, k in ((66, "shield"), (67, "rifle")):
            m = labels == i
            if not np.any(m):
                continue
            R = Rotation.from_euler("y", TILT[k], degrees=True).as_matrix()
            surface.p[m] = (surface.p[m] - HANDLE[k]) @ R.T + SOCKET[k]
            surface.n[m] = surface.n[m] @ R.T
            if k == "shield":
                # Extend the two rails between the stock handle and the
                # backing plate. Leave the full grip cross-section intact.
                u = np.clip((surface.p[m, 1] - 2.55) / 0.86, 0.0, 1.0)
                surface.p[m, 1] += 0.086 * u
        a, b, c = np.asarray(links)[labels[surface.faces]].T
        tag = np.where(b == c, b, a)
        for k in sorted(set(tag) - {"detached"}):
            chunks[str(k), surface.material] = surface.subset(tag == k)
    return src, chunks


def hands(left=1.0, right=1.0):
    """Continuous closure fractions. The actual rig exposes all 36 axes."""
    vals = np.broadcast_arrays(left, right)
    return D2R * np.concatenate(
        [OPEN + f[..., None] * (np.array(GRIP[s]) - OPEN) for s, f in zip(SIDES, vals, strict=True)],
        axis=-1,
    )


def build(output=GEAR):
    from .build import urdf, write
    from .skin import write_obj, write_skin

    output.mkdir(parents=True, exist_ok=True)
    src, chunks = geometry()
    links = vertices()
    table = skeleton()
    rest = fk(table, np.zeros(len(table)))
    pivots = {k: (CENTRES[k] if k in CENTRES else rest[k][0]) for k, _ in chunks}
    ports = [Jet(**v) for v in appearance("rx78")["ports"]]
    write_obj("rx78", src, chunks, output / "meshes", centres=pivots)
    urdf(
        "rx78",
        None,
        ports,
        output / "rx78_equipped.urdf",
        table=table,
        meshes=pivots,
        attachments=attachments(),
    )
    write_skin(
        "rx78",
        src,
        chunks,
        output / "equipped.glb",
        ports,
        table=table,
        attachments=attachments(),
        vertex_links=links,
    )
    meta = dict(
        frame="X forward, Y left, Z up, metres. Visual only.",
        joints=articulated(table),
        sockets=attachments(),
        labels={k: v for k, v in enumerate(links) if v != "detached"},
        open_deg=OPEN,
        closed_deg=GRIP,
        grip_centers_m={k: v.tolist() for k, v in SOCKET.items()},
        triangles={k: len(s.faces) for (k, _), s in chunks.items()},
    )
    write(output / "hands.json", meta)
    return meta


if __name__ == "__main__":
    from .equipment import export

    export()
