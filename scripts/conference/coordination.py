"""Enclose two normalized lengths of a joint path by chords and quintic control polygons.

All bounds here are geometric and evaluated in floating point. The finite
waypoint certificates in waypoints.py are a separate integer calculation.
"""

import argparse
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import file_digest
from ambac.twin.control.spline_clock import clamped
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_trim import FLIGHT
from scripts.conference import repath
from scripts.conference.media import OUT, pack, read

PATH = OUT / "data/coordination.json"


def enclosure(offsets, speed, subdiv=256):
    x, v = np.asarray(offsets, dtype=float), np.asarray(speed, dtype=float)
    if (
        x.ndim != 2
        or not len(x)
        or v.shape != (x.shape[1],)
        or not v.size
        or not np.all(np.isfinite(x))
        or not np.all((v > 0) & np.isfinite(v))
        or type(subdiv) is not int
        or not 1 <= subdiv <= 2048
    ):
        raise ValueError("Invalid clamped path or speed limits")
    f = clamped(x / v)
    n = subdiv * len(x)
    s = np.linspace(0, 1, n + 1)
    p, q, r = f(s), f(s, 1) / (5 * n), f(s, 2) / (20 * n * n)
    # On each short interval recover the six Bezier points from endpoint jets.
    ctrl = np.stack(
        (p[:-1], (p + q)[:-1], (p + 2 * q + r)[:-1], (p - 2 * q + r)[1:], (p - q)[1:], p[1:]), axis=1
    )
    norms = []
    for displacement in (np.diff(p, axis=0), np.diff(ctrl, axis=1)):
        a = np.abs(displacement).reshape(-1, len(v))
        norms.append([float(np.max(a, axis=1).sum()), float(a.sum())])
    low, high = np.array(norms)
    if np.any(high + 1e-10 < low) or np.any(~np.isfinite(norms)):
        raise ArithmeticError("Control polygon shorter than chord")
    return {"spans": n, "parallel_s": [low[0], high[0]], "sum_s": [low[1], high[1]]}


def calculate():
    baseline = read(OUT / "data/shapes.json")["trajectories"]
    limits = {}
    result = []
    for item in repath.load():
        key = item["key"]
        vehicle = key.split("-")[0]
        if vehicle not in limits:
            _, rig, _, _ = initial(vehicle + FLIGHT[vehicle][0])
            limits[vehicle] = np.asarray(rig.speed).tolist()
        prev = baseline[key]["offsets_rad"]
        new = item["stages"][-1]["offsets_rad"]
        pairs = []
        for x, duration in ((prev, item["original_ticks"] / 25), (new, item["ticks"] / 25)):
            outer = enclosure(x, limits[vehicle], 64)
            refined = enclosure(x, limits[vehicle])
            for field in ("parallel_s", "sum_s"):
                if not (
                    outer[field][0] - 1e-9 <= refined[field][0]
                    and refined[field][1] <= outer[field][1] + 1e-9
                ):
                    raise ArithmeticError("Inconsistent refinement")
            if refined["parallel_s"][0] > duration + 1e-7:
                raise ValueError("Physical duration below speed bound")
            pairs.append(dict(**refined, duration_s=duration))
        result.append(dict(key=key, original=pairs[0], replanned=pairs[1]))
    return dict(
        results=result,
        rate_rad_s=limits,
        version=file_digest(Path(__file__)),
        base=file_digest(OUT / "data/shapes.json"),
        paths=file_digest(OUT / "data/repath.json"),
    )


def summary(evidence):
    rows = evidence["results"]
    for field in ("parallel_s", "sum_s"):
        old, new = [np.asarray([r[k][field] for r in rows]) for k in ("original", "replanned")]
        print(
            field,
            "shorter",
            sum(old[:, 0] > new[:, 1]),
            "longer",
            sum(old[:, 1] < new[:, 0]),
            "widest",
            float(np.max(np.diff(np.vstack((old, new)), axis=1))),
        )
    print(next(r for r in rows if r["key"] == "oggo-11"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    evidence = calculate()
    if args.verify:
        if read(PATH) != evidence:
            raise ArithmeticError("Path length mismatch")
    else:
        pack(PATH, evidence)
    summary(evidence)
