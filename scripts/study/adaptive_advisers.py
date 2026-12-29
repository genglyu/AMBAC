"""Paired physical trials of small proposers, a catalogue and non-learned controls."""

import argparse
import json
import os
import platform
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.adaptive.adviser import WIDTHS, Adviser
from ambac.twin.control.adaptive.policy import repertoire
from ambac.twin.control.gate import digest, file_digest
from scripts.study.adaptive_control import measure
from scripts.study.adaptive_fit import disjoint, read
from scripts.study.adaptive_reconstruction import audit
from scripts.study.adaptive_teacher import tasks

METHODS = ("full", "memory", "constant", "projection", "linear", "rank", "generate", "combined")
LOOKUP = {"constant": "fixed", "projection": "local"}


def variants(models, names):
    result = {}
    for name in names:
        if name in ("memory", "full"):
            result[name] = None
        elif name in LOOKUP:
            result[name] = Adviser.read(LOOKUP[name])
        else:
            key = "generate" if name == "combined" else name
            result[name] = Adviser.read(models / f"{key}.npz")
            if result[name].mode != key:
                raise ValueError("Wrong model label")
    return result


def evaluate(entry, *, output, memory, models, peers, step):
    index, case, order = entry
    rows = {}
    for name in order:
        folder = output / f"case-{index:04d}" / name
        use = name in ("memory", "combined")
        trial, row = measure(
            case, name, folder, peers, memory=memory if use else None, step=step, adviser=models[name]
        )
        row.update(index=index, with_memory=use)
        if trial is not None:
            r = trial.report
            p = trial.plan
            m = row["metrics"]
            chosen = r["selected"]
            approved = next(t for t in p["predictions"] if t["candidate"] == chosen)
            records = {c.name for c in repertoire(case["family"] in ("push", "cable"))}
            row.update(
                observations=p["snapshot"]["observations"],
                selected_cost=approved["cost"],
                initial_branches=len(p["predictions"]),
                nominated=(r["adviser"] or {}).get("candidate"),
                skipped=(r["adviser"] or {}).get("skipped"),
                fallback=len(p["packets"]) > 1,
                generated=chosen not in records,
                revisions=len(p["replans"]),
                completed_with=r["completed_with"],
                proposal_ms=r["proposal_ms"],
                frame_to_advice_ms=r["frame_to_advice_ms"],
                decision_total_ms=r["total_decision_ms"],
                # Includes probe and passive time. This is measured on the physical
                # simulated body, unlike the forecast used for teacher labels.
                actual_score=m["cutoff_s"]
                + m["positive_work_J"] / 20000
                + m["torque_frac"]
                + 0.1 * m["joint_travel_rad"],
            )
        rows[name] = row
    compared = [r["observations"] for r in rows.values() if not r["with_memory"] and "observations" in r]
    if len(set(compared)) > 1:
        raise ValueError("Different probe observations in same-case model comparison")
    for name, row in rows.items():
        row["rebuild"] = audit(
            (output / f"case-{index:04d}" / name, row), memory=memory, adviser=models[name]
        )
    write(output / f"case-{index:04d}" / "results.json", rows)
    return rows


def describe(values):
    return np.percentile(values, [50, 95, 100]).tolist() if values else None


def summarize(runs, name):
    all_rows = [block[name] for block in runs]
    complete = [r for r in all_rows if "metrics" in r]
    matched = [
        (block["full"], block[name])
        for block in runs
        if block["full"]["outcome"] == "success" and block[name]["outcome"] == "success"
    ]
    info = dict(
        runs=len(all_rows),
        outcomes=dict(Counter(r["outcome"] for r in all_rows)),
        paired_outcomes=dict(
            Counter(block["full"]["outcome"] + "/" + block[name]["outcome"] for block in runs)
        ),
        complete=len(complete),
        first_choices=sum(r["initial_branches"] for r in complete),
        forecasts=sum(r["forecasts"] for r in complete),
        generated=sum(r["generated"] for r in complete),
        expanded=sum(r["fallback"] for r in complete),
        skipped=sum(bool(r["skipped"]) for r in complete),
        revisions=sum(r["revisions"] for r in complete),
        frame_over_40ms=sum(r["frame_to_advice_ms"] > 40 for r in complete),
        events=sum(r["events"] for r in all_rows),
        writes=sum(r["writes"] for r in all_rows),
        compared=len(matched),
        exact=sum(a["chosen"] == b["chosen"] for a, b in matched),
        same_final=sum(a["completed_with"] == b["completed_with"] for a, b in matched),
        faster=sum(b["frame_to_advice_ms"] < a["frame_to_advice_ms"] for a, b in matched),
    )
    for key in ("frame_to_advice_ms", "decision_ms", "proposal_ms", "forecast_ms", "wall_ms"):
        info[key] = describe([r[key] for r in complete])
    for k in (
        "actual_score",
        "selected_cost",
        "positive_work_J",
        "cutoff_s",
        "torque_frac",
        "joint_travel_rad",
    ):
        if not matched:
            continue
        values = np.array([[r.get(k, r["metrics"].get(k)) for r in pair] for pair in matched])
        info[k] = dict(
            mean=values.mean(0).tolist(),
            fraction=float(values[:, 1].sum() / values[:, 0].sum() - 1),
            relative_change=describe((values[:, 1] / values[:, 0] - 1).tolist()),
        )
    return info


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    for name in ("train", "valid", "models", "frozen"):
        p.add_argument("--" + name, type=Path, required=True)
    p.add_argument("--peer", action="append", type=Path, default=[])
    p.add_argument("--methods", nargs="+", choices=METHODS, default=METHODS)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--seed", type=int, default=20271006)
    p.add_argument("--order", type=int, default=20271005)
    p.add_argument("--count", type=int, default=100)
    p.add_argument("--step-us", type=int, choices=(2500, 5000), default=5000)
    p.add_argument("--population", choices=("new", "legacy", "wide", "transfer"), default="new")
    args = p.parse_args()
    if (
        min(args.count, args.workers) <= 0
        or "full" not in args.methods
        or len(set(args.methods)) != len(args.methods)
    ):
        p.error("Choose positive counts and distinct methods including full")
    if args.population == "transfer" and any(k in args.methods for k in ("memory", "combined")):
        p.error("A memory cannot switch vehicle calibration")
    practiced = read(args.frozen / "plan.json")["conditions"]
    memory = read(args.frozen / "candidate.json")
    conditions = (
        practiced["holdout"]
        if args.population == "legacy"
        else list(
            tasks(
                args.seed,
                args.count,
                vehicle="zaku" if args.population == "transfer" else "rx78",
                wider=args.population == "wide",
            )
        )
    )
    for other in (
        read(args.train / "plan.json")["conditions"],
        read(args.valid / "plan.json")["conditions"],
        practiced["practice"],
    ):
        disjoint(other, conditions)
    if len({c["group"] for c in conditions}) != len(conditions):
        raise ValueError("Repeated comparison case")
    models = variants(args.models, args.methods)
    training = read(args.models / "training.json")
    for method in models.values():
        if method and method.mode in WIDTHS and method.identity != training[method.mode]["weights"]:
            raise ValueError("Unexpected adviser identity")
    rng = np.random.default_rng(args.order)
    entries = [(i, case, rng.permutation(args.methods).tolist()) for i, case in enumerate(conditions)]
    args.output.mkdir(parents=True)
    write(
        args.output / "plan.json",
        dict(
            population=args.population,
            seed=args.seed,
            order_seed=args.order,
            workers=args.workers,
            step_us=args.step_us,
            conditions=conditions,
            orders=[e[2] for e in entries],
            memory=memory["sha256"],
            models={k: v.record() if v else None for k, v in models.items()},
            method=file_digest(Path(__file__)),
            python=platform.python_version(),
            platform=platform.platform(),
            peers=[str(p) for p in args.peer],
            threads={k: os.environ.get(k) for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")},
            training=digest(training),
        ),
    )
    run = partial(
        evaluate,
        output=args.output,
        memory=memory,
        models=models,
        peers=args.peer,
        step=args.step_us * 1e-6,
    )
    if args.workers > 1:
        with ProcessPoolExecutor(args.workers) as workers:
            runs = []
            for block in workers.map(run, entries):
                runs.append(block)
                print(len(runs), len(entries), flush=True)
    else:
        runs = []
        for entry in entries:
            runs.append(run(entry))
            print(len(runs), len(entries), flush=True)
    if len({r["run"] for block in runs for r in block.values()}) != len(runs) * len(args.methods):
        raise ValueError("Duplicate run in comparison")
    report = {name: summarize(runs, name) for name in args.methods}
    write(args.output / "runs.json", runs)
    write(args.output / "result.json", report)
    print(json.dumps({k: v["outcomes"] for k, v in report.items()}, indent=2))


if __name__ == "__main__":
    main()
