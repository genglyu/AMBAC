"""Long non-repeating attitude transfers with more joint-path controls."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace

import numpy as np

from .continuation import READY, D, Segment, Transfer, shape_basis, trajectory
from .experiment import save_csv
from .origin import GENERATOR
from .origin_controls import DEST
from .origin_study import BASE, initial_state, record, records, save_trace, write_json
from .origin_verify import bound_gap
from .spatial_export import orientation

OUT = DEST / "extended"
WARM = DEST.parents[1] / "models" / "origin-warm.npz"
YAW = "yaw180"
ROLL = "roll90"
SETTINGS = {
    "normal": BASE,
    "power": replace(BASE, cap=1.0e6, rate=360.0, power_limit=GENERATOR),
    "high": replace(BASE, cap=1.0e6, rate=360.0),
    "assist": replace(BASE, mode="hybrid"),
    "reserve20": BASE,
}


def fit(keys, count, q0=READY):
    """Refit the preceding shape in a richer spline, retaining both endpoints."""
    B = shape_basis(160, False, count)[0]
    k = np.array(keys).reshape(-1, D)
    q = trajectory(q0, k, 160, False)[0]
    sol = np.linalg.lstsq(B[:, :-1], q - q0 - B[:, [-1]] * (k[-1] - q0), rcond=None)[0]
    return np.vstack([sol + q0, k[-1]])


def seed_for(family):
    # The two starting paths deliberately differ. Their purpose is to land
    # in a useful basin of the nonlinear search. Only verified plans are used.
    K = records()
    if family == YAW:
        keys = fit(K["yaw90"]["plan"]["keys"], 6)
        angles = [96, 120, 144, 165, 180]
    elif family == ROLL:
        keys = fit(K["roll90"]["plan"]["keys"] + K["early"]["plan"]["keys"], 9)
        angles = [50, 68, 83, 90]
    else:
        raise ValueError("Unknown warm start")
    steps = []
    for a in angles:
        target = orientation((a, 0, 0) if family == YAW else (0, 0, a))
        task = Transfer(target, options=BASE)
        c = task.trial(seed_keys=keys, iterations=54, n=24)
        if c is None:
            raise ValueError(f"Homotopy failed at {family} {a}")
        steps.append(asdict(c.plan))
        keys = c.plan.keys
    write_json(OUT / (family + "_seeds.json"), steps)
    return steps[-1]


def load_seed(family):
    return json.loads((OUT / (family + "_seeds.json")).read_text())[-1]


def extended_search(task, seed, stages=(32, 48), iterations=60, hybrid=False, closed=False, cycles=1):
    p = seed
    k = np.array(p.keys).reshape(-1, D)
    if not hybrid and task.reserve <= 0.10 and not closed:
        try:
            task.candidates.append(task.candidate(k, p.direct, 1, 0.5, False))
        except ValueError:
            pass
    for n in stages:
        c = task.trial(
            seed_keys=k, n=n, iterations=iterations, hybrid=hybrid, closed=closed, cycles=cycles
        )
        if c:
            k = c.plan.keys
    return task


def accept(task, name, steps=2400, gap=0.012):
    # More controls can exploit narrow numerical gaps. Require a separate
    # forward run, a second fine run and a positive intersample lower bound.
    failed = []
    for c in sorted(task.candidates, key=task.score):
        try:
            candidate = task.dense(c)
            run = task.verify(candidate, name, steps, state=initial_state(task))
            if run.stats["min_clearance_m"] < gap:
                raise ValueError(f"Thin gap {run.stats['min_clearance_m']}")
            check = task.verify(candidate, name, 2 * steps, state=initial_state(task))
            test = bound_gap(task.conn.m, run.plan, check.stats["min_clearance_m"])
            rec = record(task, run)
            rec.update(confirmation=check.stats, clearance=test)
            write_json(OUT / (name + ".json"), rec)
            save_trace(OUT / (name + ".npz"), run)
            return rec
        except (AssertionError, ValueError) as e:
            failed.append(str(e))
    raise ValueError(f"No validated candidate for {name} {failed[-3:]}")


def solve(job):
    family, case = job
    p = Segment(**load_seed(family))
    task = Transfer(
        orientation(p.goal), options=SETTINGS[case], reserve=0.20 if case == "reserve20" else 0.10
    )
    tag = family + "_" + case
    with np.load(WARM) as seeds:
        k = seeds[tag].reshape(-1, D)
        moment = seeds[tag + "_mu"]
    task.candidates.append(task.candidate(k, False, 1, 0.5, case == "assist", moment))
    # Compare re-timing the archived path with another local refinement.
    for n in (32, 48):
        c = task.trial(seed_keys=k, n=n, iterations=44, hybrid=case == "assist")
        if c:
            k = c.plan.keys
    try:
        rec = accept(task, tag)
    except ValueError:
        extended_search(task, p, stages=(36, 60), iterations=94, hybrid=case == "assist")
        rec = accept(task, tag)
    s = rec["stats"]
    print(
        tag,
        round(s["duration_s"], 4),
        round(s["min_clearance_m"], 4),
        round(s["propellant_kg"], 2),
        round(s["stage_peak_power_W"] / 1e6, 3),
        flush=True,
    )
    return s


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=10)
    parser.add_argument(
        "--new-seeds", action="store_true", help="Repeat the optional exploratory continuation search"
    )
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    groups = [YAW, ROLL]
    jobs = [(g, s) for g in groups for s in SETTINGS]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        if args.new_seeds or not all((OUT / (g + "_seeds.json")).is_file() for g in groups):
            list(pool.map(seed_for, groups))
        rows = list(pool.map(solve, jobs))
    save_csv(OUT / "summary.csv", rows)


if __name__ == "__main__":
    main()
