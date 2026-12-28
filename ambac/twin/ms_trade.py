"""Compare feasible, like-for-like double excursions at a 24 m station.

Every candidate runs through both the actual coupled dynamics and the same
two-clock skin and latch tests. A failure is never priced as a short route.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

import numpy as np

from .build import write
from .ms_reel import Experiment
from .ms_tether import OUT
from .ms_wire_study import one as record
from .ms_wire_study import simulate, summarise
from .state_study import write_rows

DEST = OUT / "trade"
# Same station, transverse offset, dwell, hardware, mass and initial kick.
# Change start/stop range, reference time law and tensile force bias only.
TRAJECTORIES = {
    "cruise": (11.0, 12.0, 0.42),
    "brisk": (10.0, 11.0, 0.50),
    "quick": (9.0, 10.0, 0.57),
    "sprint": (9.0, 10.0, 0.62),
}
RANGES = {"near": (9.0, 8.6), "mid": (10.0, 10.0), "far": (11.0, 10.6)}
BIASES = (1700, 2200, 3000)
WEIGHTS = dict(balanced=(1.0, 1.0, 1.0), rapid=(1.0, 6.0, 1.0), economical=(4.0, 1.0, 1.0))
SCALES = np.array([240.0, 56.0, 175.0])  # kg, s and kJ, fixed before searching


def designs():
    jobs = {}
    for (key, (outward, inward, speed)), (at, (start, end)), load in product(
        TRAJECTORIES.items(), RANGES.items(), BIASES
    ):
        jobs[f"{key}_{at}_{load}"] = dict(
            outward=outward, inward=inward, arrival=speed, start_range=start, end_range=end, pull=load
        )
    return jobs


def values(row):
    return np.array([row["total_fuel_kg"], row["duration_s"], 0.001 * row["positive_drive_J"]])


def grade(rows, weights=WEIGHTS):
    """Label the Pareto front and return the minima for each cost ratio."""
    viable = [r for r in rows if r["accepted"]]
    for r in rows:
        r["pareto"] = False
        for key in weights:
            r[key] = None
    if not viable:
        return {}
    x = np.stack([values(r) for r in viable])
    if np.any(~np.isfinite(x)) or np.any(x <= 0):
        raise ValueError("Expected positive measured costs")
    choice = {}
    for i, r in enumerate(viable):
        r["pareto"] = not np.any((x <= x[i]).all(1) & (x < x[i]).any(1))
    for key, w in weights.items():
        w = np.array(w, dtype=float)
        if w.shape != (3,) or not np.isfinite(w).all() or w.min() < 0.0 or w.sum() == 0.0:
            raise ValueError("Use three nonnegative weights with a positive sum")
        scores = (x / SCALES) @ (w / w.sum())
        for r, s in zip(viable, scores, strict=True):
            r[key] = float(s)
        choice[key] = viable[int(np.argmin(scores))]["id"]
    return choice


def one(args):
    name, params, path, archive = args
    path.mkdir(exist_ok=True, parents=True)
    cfg = Experiment(**params)
    data = []
    for dt, file in ((0.01, "result"), (0.005, "refined")):
        d = simulate(name, cfg, path, archive, dt, save=False)
        write(path / (file + ".json"), d)
        data.append(d)
    print(name, *[r["strict_pass"] for r in data], *[round(v, 2) for v in values(data[0])], flush=True)


def accepted(d):
    return bool(
        d["strict_pass"]
        and d.get("lock")
        and d["lock"]["post_coast_omega_deg_s"] <= 0.001
        and d["lock"]["post_coast_speed_m_s"] <= 1.0e-5
    )


def collect(path):
    rows = []
    refined = []
    for name, params in designs().items():
        d, h = [
            json.loads((path / name / (file + ".json")).read_text()) for file in ("result", "refined")
        ]
        for r in (d, h):
            if r["config"] != json.loads(json.dumps(vars(Experiment(**params)))):
                raise ValueError("Stale trajectory " + name)
        base = summarise(name, d)
        base.update(
            **params,
            half_pass=h["strict_pass"],
            accepted=accepted(d) and accepted(h),
            delta_kg=float(h["total_fuel_kg"] - d["total_fuel_kg"]),
            delta_s=float(h["duration_s"] - d["duration_s"]),
        )
        rows.append(base)
        refined.append(
            dict(
                id=name,
                accepted=base["accepted"],
                **{k: h[k] for k in ("total_fuel_kg", "duration_s", "positive_drive_J")},
            )
        )
    choice = grade(rows)
    half = grade(refined)
    write_rows("summary", rows, path)
    report = dict(
        scales=SCALES.tolist(),
        weights=WEIGHTS,
        order=["fuel_kg", "time_s", "positive_kJ"],
        best=choice,
        half_best=half,
        accepted=sum(r["accepted"] for r in rows),
        count=len(rows),
        pareto=[r["id"] for r in rows if r["pareto"]],
    )
    write(path / "selection.json", report)
    print(report)
    return report


def finalists(path, archive, workers, report):
    # Publish replayable controls only for nondominated designs. The
    # coarse/refined cost statistics must match the screening runs.
    jobs = [(name, designs()[name], path, archive, True) for name in report["pareto"]]
    expected = {name: values(json.loads((path / name / "result.json").read_text())) for name, *_ in jobs}
    with ProcessPoolExecutor(workers) as pool:
        for row in pool.map(record, jobs):
            if not (row["strict_pass"] and row["half_pass"]):
                raise ArithmeticError("Unrepeatable closure")
            np.testing.assert_allclose(values(row), expected[row["id"]], rtol=1.0e-9)
    if collect(path) != report:
        raise ArithmeticError("Screen changed on replay")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--output", type=Path, default=DEST)
    parser.add_argument("--summarise", action="store_true")
    parser.add_argument(
        "--finalists", action="store_true", help="Only regenerate the Pareto trajectories"
    )
    a = parser.parse_args()
    if not a.summarise:
        if not a.archive:
            parser.error("A local mesh archive is required to compare valid runs")
        if not a.finalists:
            jobs = [(k, v, a.output / k, a.archive) for k, v in designs().items()]
            with ProcessPoolExecutor(a.workers) as pool:
                list(pool.map(one, jobs))
        finalists(a.output, a.archive, a.workers, collect(a.output))
    else:
        collect(a.output)


if __name__ == "__main__":
    main()
