"""Held-out cable and launch perturbations after choosing the trade-off grid.

Use the same guidance and controls; the plant's force law and line of
application change without retuning. These deterministic cases are a small
sensitivity screen, not a failure probability.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .build import write
from .ms_reel import Experiment
from .ms_trade import DEST, accepted, designs
from .ms_trials import read
from .ms_wire_study import simulate
from .state_study import write_rows

# e is the radial error in mm along the measured seat-to-COM line.
SCENARIOS = {
    "soft": (0.8, 0.9, 0.0),
    "stiff": (1.2, 1.1, 0.0),
    "off1": (1.0, 1.0, 1.0),
    "off3": (1.0, 1.0, 3.0),
    "soft3": (0.8, 0.9, 3.0),
    "stiff3": (1.2, 1.1, 3.0),
}


def offset_mm():
    d = read(DEST.parent / "dual/release.json")["units"]
    values = [
        1.0e3 * np.linalg.norm(np.subtract(r["seat_world_m"], r["impulse_world_m"])) for r in d.values()
    ]
    if abs(values[1] - values[0]) > 0.0001:
        raise ArithmeticError("Asymmetric release")
    return float(np.mean(values))


def job(ref, label):
    k, c, e = SCENARIOS[label]
    return Experiment(
        **designs()[ref], centering=1.0 - e / offset_mm(), stiffness=k * 200000.0, damping=c * 6500.0
    )


def one(args):
    ref, label, path, archive = args
    path.mkdir(parents=True, exist_ok=True)
    cfg = job(ref, label)
    for dt, name in ((0.01, "result"), (0.005, "refined")):
        d = simulate(ref, cfg, path, archive, dt, save=False)
        write(path / (name + ".json"), d)
    print(ref, label, d["strict_pass"], d["skin"]["first_hit_s"], flush=True)


def collect(root, refs):
    rows = []
    for ref in refs:
        for label in SCENARIOS:
            d, h = [read(root / ref / label / (s + ".json")) for s in ("result", "refined")]
            for item in (d, h):
                if item["config"] != json.loads(json.dumps(vars(job(ref, label)))):
                    raise ValueError("Wrong hardware perturbation")
            arrivals = [
                hand["arrival"] for r in (d, h) for hand in r["hands"].values() if "arrival" in hand
            ]
            hit = [r["skin"]["first_hit_s"] for r in (d, h) if r["skin"]["first_hit_s"] is not None]
            rows.append(
                dict(
                    id=ref,
                    case=label,
                    accepted=accepted(d) and accepted(h),
                    pass10=accepted(d),
                    pass5=accepted(h),
                    hit_s=min(hit, default=None),
                    peak_entry_mm=max((r["radial_m"] * 1000.0 for r in arrivals), default=None),
                    peak_tension_N=max(d["max_tension_N"], h["max_tension_N"]),
                    peak_angle_deg=max(d["max_mother_deg"], h["max_mother_deg"]),
                    fuel_kg=h["total_fuel_kg"] if accepted(h) else None,
                )
            )
    write_rows("summary", rows, root)
    for name in refs:
        found = [r for r in rows if r["id"] == name]
        print(name, sum(r["accepted"] for r in found), max(r["peak_entry_mm"] or 0.0 for r in found))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--output", type=Path, default=DEST / "sensitivity")
    parser.add_argument("--summarise", action="store_true")
    a = parser.parse_args()
    refs = read(DEST / "selection.json")["pareto"]
    if not a.summarise:
        if not a.archive:
            parser.error("Supply --archive for all mesh comparisons")
        jobs = [(k, v, a.output / k / v, a.archive) for k in refs for v in SCENARIOS]
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(one, jobs))
    collect(a.output, refs)


if __name__ == "__main__":
    main()
