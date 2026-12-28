"""Out-of-sample changes to individual reels on two time grids."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from pathlib import Path

import numpy as np

from .build import write
from .ms_turn import OUT, simulate, suite, summarize
from .state_study import write_rows

RETURNING = ("bridge/medium_268", "reserve/large_308", "reserve/medium_308")
CHANGED = ("v4_w1", "v6_w2", "v6_w3")
STATIONS = ("turn", "fast", "wide", "fast_clear", "economy", "split", "swap")
SOFT = (0.8, 0.9)
HARD = (1.2, 1.1)
LOADS = {
    "soft": (SOFT, SOFT, 0.0),
    "hard": (HARD, HARD, 0.0),
    "left_soft": (SOFT, HARD, 0.0),
    "right_soft": (HARD, SOFT, 0.0),
    "off1": (SOFT, HARD, 1.0),
    "off3": (HARD, SOFT, 3.0),
}


def offset():
    units = json.loads((OUT / "turn" / "release.json").read_text())["units"]
    values = [
        np.linalg.norm(np.subtract(d["impulse_world_m"], d["seat_world_m"])) * 1000
        for d in units.values()
    ]
    np.testing.assert_allclose(*values, atol=0.0001)
    return float(np.mean(values))


def perturb(source, label):
    l, r, d = LOADS[label]
    job = deepcopy(source)
    job["line_scale"] = {"l": list(l), "r": list(r)}
    if d:
        job["hardware"]["centering"] = 1.0 - d / offset()
    return job


def one(args):
    key, source, label, root, archive = args
    job = perturb(source, label)
    folder = root / key / label
    folder.mkdir(parents=True, exist_ok=True)
    write(folder / "input.json", job)
    log = []
    for dt, name in ((0.01, "result"), (0.005, "refined")):
        record = simulate(job, dt, archive)
        write(folder / (name + ".json"), record)
        log.append(record)
    print(key, label, *[row["strict_pass"] for row in log], flush=True)


def collect(root, keys=STATIONS):
    rows = []
    for key in keys:
        for case, (_, _, offset_mm) in LOADS.items():
            if not (root / key / case / "refined.json").is_file():
                continue
            res = [
                json.loads((root / key / case / (label + ".json")).read_text())
                for label in ("result", "refined")
            ]
            hits = [
                1000 * h["arrival"]["radial_m"]
                for r in res
                for h in r["hands"].values()
                if "arrival" in h
            ]
            rows.append(
                dict(
                    case=case,
                    offset_mm=offset_mm,
                    peak_entry_mm=max(hits, default=None),
                    peak_tension_N=max(r["max_tension_N"] for r in res),
                    **summarize(key, *res),
                )
            )
    write_rows("summary", rows, root)
    print(len(rows), sum(r["accepted"] for r in rows))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--output", type=Path)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--retune", action="store_true")
    mode.add_argument(
        "--returning",
        action="store_true",
        help="Repeat in-flight replans with non-nominal cables and ejection offsets",
    )
    p.add_argument("--only", nargs="+")
    p.add_argument("--summarise", action="store_true")
    a = p.parse_args()
    keys = RETURNING if a.returning else CHANGED if a.retune else STATIONS
    group = "reserve" if a.returning else "retune" if a.retune else ""
    dest = a.output or OUT / group / "stress"
    if a.only and set(a.only) - set(keys):
        p.error("Choose from " + ", ".join(keys))
    if not a.summarise:
        if not a.archive:
            p.error("Supply --archive for independent validation")
        if a.returning:
            from .ms_inbound import orders

            jobs = {k: orders(k.split("/")[0])[k.split("/")[1]] for k in keys}
        elif a.retune:
            from .ms_redirect_study import orders

            jobs = orders(retune=True)
        else:
            jobs = suite()
        tests = [(k, jobs[k], label, dest, a.archive) for k in (a.only or keys) for label in LOADS]
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(one, tests))
    collect(dest, keys)
