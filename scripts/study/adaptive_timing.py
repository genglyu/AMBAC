"""Interleave two source snapshots on the same frozen practice/holdout design."""

import argparse
import json
import os
import platform
import sys
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
from multiprocessing import get_context
from pathlib import Path

import numpy as np


def reader(path):
    return json.loads(path.read_text())


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def worker(root, case, dest, memory):
    """Each interpreter owns one version and its own reusable calibration."""
    if sys.path[0] != str(root):
        sys.path.insert(0, str(root))
    from ambac.twin import ROOT
    from scripts.study.adaptive_control import measure

    if ROOT.resolve() != root or not Path(
        sys.modules[measure.__module__].__file__
    ).resolve().is_relative_to(root):
        raise ValueError("Controller and measurement script must belong to the designated source")
    _, row = measure(case, "memory", dest, [], memory=memory)
    return row


def paired(plan, output):
    rng = np.random.default_rng(plan["seed"])
    # Adjacent AB / BA pairs. Reverse the first measurement for each
    # condition on its next visit. No simultaneous timing of the two variants.
    order = rng.permutation(len(plan["cases"]))
    for repeat in range(plan["repeats"]):
        for j, i in enumerate(order):
            case = plan["cases"][int(i)]
            folder = output / f"{repeat:02d}-{i:03d}"
            yield case, folder, ("before", "after") if (j + repeat) % 2 == 0 else ("after", "before")


def trial_difference(path):
    with np.load(path / "before/trace.npz") as a, np.load(path / "after/trace.npz") as b:
        fields = ("qpos", "qvel", "request")
        if any(a[k].shape != b[k].shape for k in fields):
            return None
        return {k: float(np.max(abs(a[k] - b[k]))) for k in fields}


def summarize(records):
    summary = dict(pairs=len(records))
    for name in ("before", "after"):
        trials = [r[name] for r in records]
        times = [r["decision_ms"] for r in trials if "decision_ms" in r]
        row = dict(
            completed=sum(t["outcome"] == "success" for t in trials),
            timed=len(times),
            over_40ms=sum(t > 40 for t in times),
            predictions=sum(t.get("forecasts", 0) for t in trials),
        )
        for key in ("decision_ms", "forecast_ms", "fit_ms", "wall_ms"):
            values = [t[key] for t in trials if key in t]
            row[key] = np.percentile(values, [50, 95, 100]).tolist() if values else None
        summary[name] = row
    summary["faster"] = sum(
        r["after"]["decision_ms"] < r["before"]["decision_ms"]
        for r in records
        if all("decision_ms" in r[k] for k in ("before", "after"))
    )
    summary["matched"] = sum(
        r["diff"] is not None
        and all(
            r["after"][k] == r["before"][k] for k in ("forecasts", "chosen", "outcome", "model_correct")
        )
        for r in records
    )
    summary["max_difference"] = {
        k: max((r["diff"][k] for r in records if r["diff"]), default=None)
        for k in ("qpos", "qvel", "request")
    }
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--before", nargs=2, type=Path, metavar=("SOURCE", "STUDY"), required=True)
    parser.add_argument("--after", nargs=2, type=Path, metavar=("SOURCE", "STUDY"), required=True)
    parser.add_argument("--seed", type=int, default=20270418)
    parser.add_argument("--repeats", type=int, default=2)
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("Require at least one paired visit")
    variants = {name: [p.resolve() for p in getattr(args, name)] for name in ("before", "after")}
    source = {k: v[0] for k, v in variants.items()}
    groups = [reader(p / "plan.json")["conditions"] for _, p in variants.values()]
    if groups[0] != groups[1]:
        parser.error("Different practice or held-out conditions")
    memory = {k: reader(p / "candidate.json") for k, (_, p) in variants.items()}
    plan = dict(
        cases=groups[0]["holdout"],
        seed=args.seed,
        repeats=args.repeats,
        source={k: str(p) for k, p in source.items()},
        memory={k: data["sha256"] for k, data in memory.items()},
        python=platform.python_version(),
        platform=platform.platform(),
        threads={k: os.environ.get(k) for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")},
    )
    args.output.mkdir(parents=True)
    save(args.output / "plan.json", plan)
    records = []
    with ExitStack() as stack:
        jobs = {
            name: stack.enter_context(ProcessPoolExecutor(1, mp_context=get_context("spawn")))
            for name in variants
        }
        for case, dest, order in paired(plan, args.output):
            rows = {}
            for name in order:
                rows[name] = (
                    jobs[name].submit(worker, source[name], case, dest / name, memory[name]).result()
                )
            diff = trial_difference(dest) if all("metrics" in r for r in rows.values()) else None
            record = dict(group=case["group"], order=order, diff=diff, **rows)
            save(dest / "pair.json", record)
            records.append(record)
            print(len(records), dest.name, *[rows[k]["outcome"] for k in variants], flush=True)
    report = summarize(records)
    save(args.output / "result.json", report)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
