"""The shared analytical plant. It does not read meshes, skins or textures.

The nominal straight height is exactly 18 m. All 20 hinge coordinates, boxes,
masses and inertias are identical for both tests. Only sites and supplies vary.
"""

import json
from functools import lru_cache

import numpy as np

from . import OUT, VEHICLES, common
from .common import AUX_N, D2R, LEG_N, MAIN_N, SIDES, Jet, Joint, unit

GROSS = 60000.0
SLEEVE = 0.1
HEIGHT = 18.0


@lru_cache(maxsize=1)
def joints():
    rows = []

    def chain(parent, link, side, base, parts):
        for i, (name, axis, lo, hi, cap, speed) in enumerate(parts):
            k = name + "_" + side
            child = link if i + 1 == len(parts) else k + "_bearing"
            rows.append(
                Joint(
                    k,
                    parent,
                    child,
                    base if i == 0 else [0, 0, 0],
                    axis,
                    [lo, hi],
                    cap * 1000.0,
                    speed * D2R,
                )
            )
            parent = child

    for s, d in zip(SIDES, (1, -1), strict=True):
        arm = "upper_" + s
        chain(
            "hull",
            arm,
            s,
            [0, 2.97 * d, 4.8],
            [
                ("shoulder_pitch", [0, -1, 0], -85, 130, 680, 95),
                ("shoulder_out", [d, 0, 0], -8, 98, 680, 95),
                ("shoulder_twist", [0, 0, d], -53, 53, 400, 115),
            ],
        )
        chain(arm, "fore_" + s, s, [0, 0, -2.5], [("elbow", [0, -1, 0], -5, 127, 420, 110)])
    for s, d in zip(SIDES, (1, -1), strict=True):
        thigh, shin, foot = [p + "_" + s for p in ("thigh", "shin", "foot")]
        chain(
            "hull",
            thigh,
            s,
            [0, 1.24 * d, 0],
            [
                ("hip_pitch", [0, -1, 0], -51, 94, 950, 85),
                ("hip_out", [d, 0, 0], -3, 64, 950, 85),
                ("hip_twist", [0, 0, d], -47, 47, 530, 95),
            ],
        )
        chain(thigh, shin, s, [0, 0, -3.50], [("knee", [0, 1, 0], -4, 118, 830, 100)])
        chain(
            shin,
            foot,
            s,
            [0, 0, -5.35],
            [
                ("ankle_roll", [d, 0, 0], -36, 36, 420, 100),
                ("ankle_pitch", [0, 1, 0], -58, 64, 440, 105),
            ],
        )
    return tuple(rows)


def limits():
    return common.limits(joints())


def fk(q):
    return common.fk(joints(), q)


def load(key):
    if key not in VEHICLES:
        raise ValueError(key)
    return json.loads((OUT / key / "rig.json").read_text(encoding="utf-8"))


def box(mass, p, size):
    return dict(mass=mass, center=p, size=size)


def boxes():
    """Solid blocks in link-local frames. Sizes are full widths, SI."""
    parts = {}
    for s in SIDES:
        parts["upper_" + s] = [box(2000, [0, 0, -0.96], [1.35, 1.40, 2.54])]
        parts["fore_" + s] = [box(2100, [0, 0, -1.60], [1.20, 1.20, 3.0])]
        parts["thigh_" + s] = [box(4700, [0, 0, -1.73], [1.64, 1.55, 3.00])]
        parts["shin_" + s] = [box(4900, [0, 0, -2.63], [1.70, 1.64, 4.74])]
        parts["foot_" + s] = [box(1700, [0.40, 0, -0.94], [3.22, 1.82, 1.32])]
    mass = GROSS - sum(v[0]["mass"] for v in parts.values()) - 10 * SLEEVE
    return {
        "hull": [
            box(7000, [0, 0, 0.45], [2.30, 3.50, 2.0]),
            box(mass - 14000, [0, 0, 3.425], [2.5, 3.84, 3.95]),
            box(2000, [0, 0, 6.475], [1.72, 1.82, 2.15]),
            box(5000, [-2, 0, 3.975], [1.50, 2.65, 2.65]),
        ],
        **parts,
    }


def blocks(payload=None, *, table=None):
    """Parallel-axis sum, optionally for additional rigid payloads per link."""
    parts = boxes()
    budget = GROSS
    for link, additions in (payload or {}).items():
        parts[link].extend(additions)
        budget += sum(b["mass"] for b in additions)
    if table is None:
        table = joints()
    # Extra massless hinges borrow the small bearing mass from the trunk.
    parts["hull"][1]["mass"] -= SLEEVE * (len(table) - len(joints()))
    return aggregate(parts, table, budget)


def aggregate(parts, table, budget):
    """Parallel-axis sum, with one small bearing on each massless hinge."""
    result = {}
    for k, group in parts.items():
        m = sum(b["mass"] for b in group)
        c = sum(b["mass"] * np.array(b["center"]) for b in group) / m
        inertia = np.zeros((3, 3))
        for b in group:
            r = np.array(b["center"]) - c
            cov = np.diag(np.square(b["size"]) / 12)
            if "rotation" in b:
                axes = np.asarray(b["rotation"])
                cov = axes @ cov @ axes.T
            cov += np.outer(r, r)
            inertia += b["mass"] * (np.trace(cov) * np.eye(3) - cov)
        result[k] = dict(mass=m, com=c.tolist(), inertia=inertia.tolist(), boxes=group)
    for j in table:
        if j.link not in result:
            result[j.link] = dict(
                mass=SLEEVE, com=[0] * 3, inertia=(np.eye(3) * 0.001).tolist(), boxes=[]
            )
    if abs(sum(b["mass"] for b in result.values()) - budget) > 1.0e-7:
        raise AssertionError("Check mass budget")
    return result


def layout(key):
    """Design approximations in link coordinates. +Z of every site is thrust.
    Rims suggest the locations and directions, not thrust, mass or a joint axis.
    """
    if key not in VEHICLES:
        raise ValueError(key)
    jets = []

    def add(name, link, g, p, n, cap, source):
        jets.append(Jet(name, link, g, p, unit(n).tolist(), cap, link if g != "main" else name, source))

    z = key == "zaku"
    beta = D2R * (51.47 if z else 30)
    for s, d in zip(SIDES, (1, -1), strict=True):
        add(
            "main_" + s,
            "hull",
            "main",
            [-3.32, d * 0.62, 2.29] if z else [-2.21, d * 0.84, 2.24],
            [np.sin(beta), 0, np.cos(beta)],
            MAIN_N,
            "rim-inspired",
        )
    if z:
        # Mirrored onto the neutral leg, whose lateral axis is exactly horizontal.
        for j, (x, y, h, ax, ay, az) in enumerate(
            [
                (-1.03, -0.72, -4.25, 0.52, 0.55, 0.65),
                (-1.45, 0, -4.25, 0.88, 0, 0.47),
                (-1.03, 0.72, -4.25, 0.52, -0.55, 0.65),
            ],
            1,
        ):
            for s, d in zip(SIDES, (1, -1), strict=True):
                add(
                    f"calf{j}_{s}",
                    "shin_" + s,
                    "calf",
                    [x, d * y, h],
                    [ax, d * ay, az],
                    LEG_N / 3,
                    "rim-inspired",
                )
    for s, d in zip(SIDES, (1, -1), strict=True):
        kind = "kit" if z else "sole"
        seats = [(1.4, 0), (-0.73, 0)] if z else [(1.32, -0.57), (1.32, 0.57), (0.74, 0), (0.02, 0)]
        for j, (x, y) in enumerate(seats, 1):
            add(
                f"{kind}{j}_{s}",
                "foot_" + s,
                kind,
                [x, d * y, -1.61],
                [0, 0, 1],
                LEG_N / 4,
                "retrofit" if z else "assumed-sole",
            )
    for s, d in zip(SIDES, (1, -1), strict=True):

        def port(name, link, p, n, s=s):
            add(f"rcs_{name}_{s}", link, "rcs", p, n, AUX_N, "supplement")

        port("chest", "hull", [1.32, 0.84 * d, 3.37], [-1, 0, 0])
        port("pack", "hull", [-2.82, 0.78 * d, 3.62], [1, 0, 0])
        port("dorsal", "hull", [-2, 0.78 * d, 5.37], [0, 0, -1])
        port("waist", "hull", [0, 1.99 * d, 2.45], [0, -d, 0])
        port("side", "upper_" + s, [0, 0.77 * d, 0], [0, -d, 0])
        port("cap", "upper_" + s, [0, 0.53 * d, 0.40], [0, 0, -1])
        port("knee", "shin_" + s, [0.92, 0, -2.65], [-1, 0, 0])
        port("heel", "shin_" + s, [-0.92, 0, -2.65], [1, 0, 0])
        port("outside", "shin_" + s, [0, 0.89 * d, -2.65], [0, -d, 0])
        port("front", "foot_" + s, [2.08, 0, -0.91], [-1, 0, 0])
        port("rear", "foot_" + s, [-1.28, 0, -0.91], [1, 0, 0])
        port("base", "foot_" + s, [0.35, 0, -1.67], [0, 0, 1])
    add("rcs_pelvis", "hull", "rcs", [0, 0, -0.62], [0, 0, 1], AUX_N, "supplement")
    return jets
