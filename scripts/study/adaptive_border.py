"""Repeat the three exceptional tasks under both integration steps and fresh sensor noise."""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from scripts.study.adaptive_advisers import evaluate, variants
from scripts.study.adaptive_teacher import tasks

EXCEPTIONS = ((20271006, 100, 339), (20271012, 200, 134), (20271012, 200, 596))


def trial(args):
    i, case, out, peers, models, step = args
    result = evaluate(
        (i, case, list(models)),
        output=out,
        memory=None,
        models=models,
        peers=peers,
        step=step,
    )
    return {
        name: dict(
            outcome=r["outcome"],
            reason=r.get("reason"),
            writes=r["writes"],
            reconstructed=r["rebuild"]["reconstructed"],
            choice=r.get("chosen"),
            drift_deg=r.get("metrics", {}).get("joint_drift_deg"),
        )
        for name, r in result.items()
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--peer", type=Path, action="append", default=[])
    p.add_argument("--models", type=Path, required=True)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--count", type=int, default=64)
    p.add_argument("--seed", type=int, default=20271014)
    a = p.parse_args()
    if min(a.count, a.workers) < 1:
        p.error("Positive counts required")
    a.output.mkdir(parents=True)
    models = variants(a.models, ("full", "generate"))
    rng = np.random.default_rng(a.seed)
    jobs = []
    blocks = []
    for seed, n, index in EXCEPTIONS:
        case = list(tasks(seed, n))[index]
        seeds = [case["seed"]] + rng.integers(1, 2**31, size=a.count).tolist()
        if len(set(seeds)) != len(seeds):
            raise ValueError("Repeated sensor draws")
        for us in (5000, 2500):
            blocks.append(dict(start=len(jobs), case=case, seeds=seeds, step_us=us))
            for s in seeds:
                jobs.append((len(jobs), case | dict(seed=s), a.output, a.peer, models, us * 1e-6))
    with ProcessPoolExecutor(a.workers) as pool:
        runs = list(pool.map(trial, jobs))
    for b in blocks:
        i = b["start"]
        b["original"] = runs[i]
        b["other"] = dict(
            Counter("/".join(r[k]["outcome"] for k in models) for r in runs[i + 1 : i + 1 + a.count])
        )
        print(b["case"]["family"], b["step_us"], b["original"], b["other"])
    write(a.output / "runs.json", runs)
    write(a.output / "sensitivity.json", dict(seed=a.seed, models=list(models), groups=blocks))


if __name__ == "__main__":
    main()
