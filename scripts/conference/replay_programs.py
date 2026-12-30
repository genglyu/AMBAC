"""Independently integrate the saved second-round commands, including both coast windows.

An optional directory with the initial solve's state samples allows a second comparison.
No original solve output is modified. A shard operates on complete trajectories.
"""

import argparse
import random
from pathlib import Path

import numpy as np

from scripts.conference import direct_records as dr
from scripts.conference import renewed, valve_test

FIELDS = ("t", "qpos", "qvel", "u", "tau", "integrals", "H", "com", "axes")


def check_samples(z, path):
    with np.load(path, allow_pickle=False) as samples:
        if set(samples.files) != set(FIELDS):
            raise ValueError("Missing state channels")
        for k in FIELDS:
            replayed = z[k][::24]
            if not np.isfinite(replayed).all():
                raise ArithmeticError("Nonfinite sample")
            np.testing.assert_allclose(replayed, samples[k], rtol=1e-9, atol=1e-9, equal_nan=False)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--samples", type=Path)
    p.add_argument("--shard", type=int, nargs=2, metavar=("INDEX", "COUNT"), default=(0, 1))
    p.add_argument(
        "--valves", action="store_true", help="Reproduce shutoff and correction outcomes instead"
    )
    args = p.parse_args()
    i, n = args.shard
    if not 0 <= i < n or args.valves and args.samples:
        p.error("Invalid partition or incompatible options")
    candidates = renewed.load()
    if args.valves:
        rows = dr.load() + candidates
        pairs = list(zip(valve_test.selected(rows), valve_test.load(rows), strict=True))
        for r, record in pairs[i::n]:
            current = valve_test.compare(r)
            valve_test.check(r, current)
            compare(record, current)
            print("VALVES", dr.identifier(dr.code(r)), flush=True)
        return
    rows = [r for r in candidates if r["passed"]]
    random.Random(20261230).shuffle(rows)
    for r in rows[i::n]:
        slot = dr.code(r)
        key = dr.identifier(slot)
        z = renewed.check(slot, r, replay=True)
        if args.samples:
            check_samples(z, args.samples / (key + ".npz"))
        print("REPLAY", key, flush=True)


def compare(a, b):
    """Numerical roundoff is allowed, absent and invalid outcomes must remain absent and invalid."""
    if isinstance(a, dict):
        if not isinstance(b, dict) or a.keys() != b.keys():
            raise ValueError("Changed ablation decision")
        for key, v in a.items():
            compare(v, b[key])
    elif isinstance(a, list):
        for x, y in zip(a, b, strict=True):
            compare(x, y)
    elif isinstance(a, float):
        if not np.isfinite(a) or not np.isclose(a, b, rtol=1e-7, atol=1e-8):
            raise ArithmeticError("Changed ablation value")
    elif a != b or type(a) is not type(b):
        raise ValueError("Changed ablation label")


if __name__ == "__main__":
    main()
