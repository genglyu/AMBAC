"""Finite, exact-arithmetic speed witnesses for the late motions in the frozen catalogue.

A certificate is an ordered subsequence of samples on a specified shape.
Its units are integer microdegrees, microdegrees/second and nanoseconds.
It applies even if the motion reverses or leaves the shape between visits.
"""

import argparse
import math
from fractions import Fraction
from functools import lru_cache
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import digest, file_digest
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_trim import FLIGHT
from scripts.conference.media import OUT, pack, read

PI_LO = Fraction(314159265358979, 10**14)
PI_HI = Fraction(314159265358980, 10**14)
MICRO = 1_000_000
NS = 1_000_000_000
SUBDIVISIONS = 8
TOLERANCES = (0, 10000, 100000, 250000, 500000, 1000000, 2000000, 5000000)
DEADLINE = 18 * NS


def scaled_bounds(radians):
    y = radians * (180 * MICRO)
    if y < 0:
        return y / PI_LO, y / PI_HI
    return y / PI_HI, y / PI_LO


@lru_cache(maxsize=16384)
def weights(m, i):
    """Exact de Boor basis in units of one knot span, including endpoint knots."""
    if not 0 <= i <= m * SUBDIVISIONS:
        raise ValueError("Phase outside the shape")
    t = Fraction(i, SUBDIVISIONS)
    # knots 0,...,0,1,...,m-1,m,...,m, end multiplicity 6
    first = min(int(t), m - 1)
    x = [[Fraction(int(a == b)) for b in range(6)] for a in range(6)]
    for r in range(1, 6):
        for j in range(5, r - 1, -1):
            left = max(0, first + j - 5)
            right = min(m, first + j - r + 1)
            u = (t - left) / (right - left)
            x[j] = [(1 - u) * a + u * b for a, b in zip(x[j - 1], x[j], strict=True)]
    if min(x[5]) < 0 or sum(x[5]) != 1:
        raise ArithmeticError("Nonconvex quintic weights")
    return first, tuple(x[5])


def exact_pose(controls, i):
    m = len(controls)
    first, b = weights(m, i)
    # Three zero offsets followed by m learned or optimized offsets, last repeated twice.
    pairs = [(c, controls[min(first + j - 3, m - 1)]) for j, c in enumerate(b) if c and first + j >= 3]
    values = []
    for k in range(len(controls[0])):
        x = sum((c * Fraction.from_float(float(q[k])) for c, q in pairs), Fraction())
        lo, hi = scaled_bounds(x)
        value = round(lo)
        if not (value - 1 <= lo <= hi <= value + 1):
            raise ArithmeticError("Insufficient rounding budget")
        values.append(value)
    return values


def speed(key):
    _, rig, _, _ = initial(key + FLIGHT[key][0])
    return [math.ceil(scaled_bounds(Fraction.from_float(float(x)))[1]) for x in rig.speed]


def segment(a, b, v, tol):
    return max(
        max(0, abs(y - x) - 2 * (tol + 1)) * NS // rate for x, y, rate in zip(a, b, v, strict=True)
    )


def search(q, rates, tol):
    """Longest sum of valid segment bounds. The path includes both endpoints."""
    q, rates = np.asarray(q, dtype=np.int64), np.asarray(rates, dtype=np.int64)
    if np.any(abs(q) > 360 * MICRO) or np.any(rates < MICRO) or len(q) > 1000 or tol < 0:
        raise ValueError("Outside integer search limits")
    back = np.zeros(len(q), dtype=int)
    cost = np.zeros(len(q), dtype=np.int64)
    for j in range(1, len(q)):
        delta = np.maximum(abs(q[j] - q[:j]) - 2 * (tol + 1), 0)
        score = (delta * NS // rates).max(axis=1) + cost[:j]
        back[j] = int(score.argmax())
        cost[j] = score[back[j]]
    ids = [len(q) - 1]
    while ids[-1] > 0:
        ids.append(int(back[ids[-1]]))
    return dict(tolerance_microdeg=tol, nanoseconds=int(cost[-1]), indices=ids[::-1])


def verify(controls, rates, record, tol):
    n = len(controls) * SUBDIVISIONS
    ix = record["indices"]
    if (
        record["tolerance_microdeg"] != tol
        or not ix
        or ix[0] != 0
        or ix[-1] != n
        or any(type(i) is not int or not 0 <= i <= n for i in ix)
        or any(a >= b for a, b in zip(ix[:-1], ix[1:], strict=True))
        or any(type(r) is not int or r <= 0 for r in rates)
    ):
        raise ValueError("Wrong waypoint order, tolerance or rate")
    q = [exact_pose(controls, i) for i in ix]
    t = sum(segment(a, b, rates, tol) for a, b in zip(q[:-1], q[1:], strict=True))
    if type(record["nanoseconds"]) is not int or t != record["nanoseconds"]:
        raise ArithmeticError("Wrong duration witness")
    return t


def catalogue(folder):
    sources = ("sphere", "practice", "expanded")
    params = read(folder / "shapes.json")
    if params["sources"] != [file_digest(folder / (k + ".json")) for k in sources]:
        raise ValueError("Wrong ordering catalogue")
    results = sum((read(folder / (k + ".json"))["results"] for k in sources), [])
    paths = params["trajectories"]
    selected = read(folder / "expanded.json")["stages"][-1]["witness"]
    if len(paths) != 130 or selected != {k: v["index"] for k, v in paths.items()}:
        raise ValueError("Unexpected shape selection")
    for k, v in sorted(paths.items()):
        task = results[v["index"]]
        params = {j: v[j] for j in ("offsets_rad", "clock_coefficients")}
        if (
            not task["passed"]
            or k != f"{task['vehicle']}-{task['axis']:02d}"
            or digest(params) != task["controls"]
        ):
            raise ValueError("Wrong trajectory in catalogue")
        if task["time_s"] > 18:
            yield k, task["vehicle"], v["offsets_rad"]


def study(folder, verify_only=False):
    target = folder / "waypoints.json"
    info = dict(
        source=file_digest(folder / "shapes.json"),
        method=file_digest(Path(__file__)),
        subdivisions=SUBDIVISIONS,
        tolerances_microdeg=list(TOLERANCES),
    )
    archive = read(target) if verify_only else {}
    if verify_only and any(archive[k] != v for k, v in info.items()):
        raise ValueError("Different archive inputs")
    records = {}
    for label, key, x in catalogue(folder):
        rates = speed(key)
        if verify_only:
            row = archive["records"][label]
            if row["rate_microdeg_s"] != rates:
                raise ValueError("Wrong joint rating")
        else:
            q = [exact_pose(x, i) for i in range(len(x) * SUBDIVISIONS + 1)]
            row = dict(rate_microdeg_s=rates, witnesses=[search(q, rates, t) for t in TOLERANCES])
        for rec, tol in zip(row["witnesses"], TOLERANCES, strict=True):
            verify(x, rates, rec, tol)
        records[label] = row
        print(label, *(round(z["nanoseconds"] / NS, 4) for z in row["witnesses"]), flush=True)
    if len(records) != 22 or (verify_only and set(archive["records"]) != set(records)):
        raise ValueError("Wrong late set")
    if not verify_only:
        pack(target, dict(**info, records=records))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data", type=Path, default=OUT / "data")
    p.add_argument("--verify", action="store_true")
    args = p.parse_args()
    study(args.data, args.verify)
