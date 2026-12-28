"""Visual registration of the two locally supplied models. Lengths are metres.

The positive body axes point forward, left and up. Hinges are deviations from
the supplied bind poses. Co-located hinges use the same ordering in all exports.
"""

import json
from functools import lru_cache

import numpy as np

from . import OUT
from .common import D2R, SIDES, Joint, fk, unit

# Source coordinates are +X left, +Y up, +Z forward. Ignore rifle and antenna
# when setting the nominal Zaku head height. Both bind poses have two feet down.
SCALE = {"rx78": 18.0 / 46.28245, "zaku": 17.5 / (116.0 - 0.10872)}
HIP = {"rx78": 27.1, "zaku": 70.1}
ATTRIBUTION = {
    "rx78": (
        "Gundam (THE ORIGIN ver)",
        "みそ太郎",
        "https://sketchfab.com/3d-models/the-origingundamthe-origin-ver-b1fbcc97214a431bbc024f7bc929c41a",
    ),
    "zaku": (
        "Red Zaku",
        "wintrez",
        "https://sketchfab.com/3d-models/red-zaku-2c4bbfc7eddb4ae7b66ace25d8929863",
    ),
}
# Source-space centres of the hinges. The elbow, knee and ankle axes use the
# circular bearings in the GLB. The right Zaku arm starts flexed with its load.
PIVOTS = {
    "rx78": {
        "upper_l": [6.62, 38.52, -0.87],
        "fore_l": [6.72, 32, -0.87],
        "upper_r": [-6.62, 38.52, -0.87],
        "fore_r": [-6.72, 32, -0.87],
        "thigh_l": [3.2, 27.1, 0],
        "shin_l": [3.2, 16.86, 0.19],
        "foot_l": [3.2, 4.12, -0.44],
        "thigh_r": [-3.2, 27.1, 0],
        "shin_r": [-3.2, 16.86, 0.19],
        "foot_r": [-3.2, 4.12, -0.44],
    },
    "zaku": {
        "upper_l": [22.13, 99.02, 0.81],
        "fore_l": [27.73, 75.61, -4.65],
        "upper_r": [-22.07, 99.69, -0.49],
        "fore_r": [-26.38, 86.67, 19.83],
        "thigh_l": [13.1, 70.1, 0],
        "shin_l": [18.99, 46.47, 1.9],
        "foot_l": [26.36, 7.2, 1.58],
        "thigh_r": [-10.7, 70.1, -0.6],
        "shin_r": [-16.94, 46.47, -1.31],
        "foot_r": [-23.6, 7.2, -4.6],
    },
}


def register(key, p):
    return (np.asarray(p, float)[..., [2, 0, 1]] - [0, 0, HIP[key]]) * SCALE[key]


def native(a):
    """Convert a simulation vector to a glTF vector (Y up)."""
    return np.asarray(a)[..., [1, 2, 0]]


def anchors(key):
    return {"hull": np.zeros(3), **{k: register(key, p) for k, p in PIVOTS[key].items()}}


@lru_cache(maxsize=2)
def joints(key):
    z = key == "zaku"
    ctr = anchors(key)
    rows = []

    def chain(parent, link, side, parts):
        base = ctr[link] - ctr[parent]
        for i, (name, axis, lo, hi, cap, speed) in enumerate(parts):
            k = name + "_" + side
            child = link if i + 1 == len(parts) else k + "_bearing"
            rows.append(
                Joint(
                    k,
                    parent,
                    child,
                    base.tolist(),
                    unit(axis).tolist(),
                    [lo, hi],
                    cap * 1000,
                    speed * D2R,
                )
            )
            parent = child
            base = np.zeros(3)

    for s, d in zip(SIDES, [1, -1], strict=True):
        arm = "upper_" + s
        fore = "fore_" + s
        roll_axis = unit(ctr[arm] - ctr[fore])
        elbow = ([-0.039, -0.969, -0.244] if d > 0 else [-0.047, -0.911, 0.410]) if z else [0, -1, 0]
        loaded = z and d < 0
        chain(
            "hull",
            arm,
            s,
            [
                ("shoulder_pitch", [0, -1, 0], -85, 55 if loaded else 130, 680, 95),
                ("shoulder_out", [d, 0, 0], -8, 66 if z else 98, 680, 95),
                ("shoulder_twist", d * roll_axis, -53, 53, 400, 115),
            ],
        )
        chain(arm, fore, s, [("elbow", elbow, -92 if loaded else -5, 24 if loaded else 127, 420, 110)])
    for s, d in zip(SIDES, [1, -1], strict=True):
        thigh, shin, foot = (j + "_" + s for j in ("thigh", "shin", "foot"))
        knee = ([0, 0.981, 0.195] if d > 0 else [0.405, 0.893, -0.195]) if z else [0, 1, 0]
        heading = np.arctan2(-0.411, 0.912) if z and d < 0 else 0.0
        chain(
            "hull",
            thigh,
            s,
            [
                ("hip_pitch", [0, -1, 0], -51, 94, 950, 85),
                ("hip_out", [d, 0, 0], -11 if z else -3, 52 if z else 64, 950, 85),
                ("hip_twist", d * unit(ctr[thigh] - ctr[shin]), -9 if z else -47, 47, 530, 95),
            ],
        )
        chain(thigh, shin, s, [("knee", knee, -4, 118, 830, 100)])
        chain(
            shin,
            foot,
            s,
            [
                ("ankle_roll", [d * np.cos(heading), d * np.sin(heading), 0], -36, 36, 420, 100),
                ("ankle_pitch", [-np.sin(heading), np.cos(heading), 0], -58, 64, 440, 105),
            ],
        )
    return tuple(rows)


def appearance(key):
    return json.loads((OUT / key / "appearance.json").read_text(encoding="utf-8"))


def offset(key):
    """Visual bind offsets, in radians. They never enter the dynamic model."""
    if key == "rx78":
        return np.zeros(20)
    if key != "zaku":
        raise ValueError(key)
    return D2R * np.array([0, -1, 0, 0, 5, 1, 10, -70] + [0, 0, 0, 0, 0, -13] * 2)


def compression(key):
    """Visual limits only. A negative span limits angles above the edge."""
    if key != "zaku":
        return {}
    limits = {j.name: [-6 * D2R, 3 * D2R] for j in joints(key) if j.name.startswith("hip_twist_")}
    limits["shoulder_pitch_r"] = [23 * D2R, -12 * D2R]
    return limits


def retarget(key, q):
    a = np.asarray(q) + offset(key)
    soft = compression(key)
    for i, j in enumerate(joints(key)):
        if j.name in soft:
            edge, extent = soft[j.name]
            d = a[..., i] - edge
            a[..., i] = np.where(d * extent >= 0, a[..., i], edge + extent * np.tanh(d / extent))
    return a


def visual_fk(key, q):
    return fk(joints(key), retarget(key, q))
