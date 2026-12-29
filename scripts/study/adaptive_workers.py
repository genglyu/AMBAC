"""Interleave serial and parallel prediction on identical measured tasks."""

import argparse
import json
import os
import platform
from pathlib import Path

import numpy as np

from ambac.twin import ROOT
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.controller import ForecastPool
from scripts.study.adaptive_control import measure
from scripts.study.adaptive_reconstruction import audit
from scripts.study.adaptive_timing import paired, reader, save


def strong_push():
    ex = ROOT / "examples/weftlark"
    job = reader(ex / "replan.json")
    scene = reader(ex / "replan.scene.json")
    return dict(
        job=job,
        scene=scene,
        family="push",
        noise=reader(ex / "noisy.json"),
        seed=1482,
        group=digest(dict(job=job, scene=scene)),
    )


def visit(case, folder, order, memory, pool, peers):
    """Time calls first, then rederive both sets of proposals independently."""
    rows = {}
    for name in order:
        trial, row = measure(
            case,
            case["mode"],
            folder / name,
            peers,
            memory=memory if case["mode"] == "memory" else None,
            pool=pool if name == "after" else None,
        )
        if trial is None:
            raise ValueError(f"Missing comparison at {folder}")
        report = trial.report
        rows[name] = row | dict(
            series=report["weftlark"]["series_sha256"],
            completed_with=report["completed_with"],
            frame_to_advice_ms=report["frame_to_advice_ms"],
            total_decision_ms=report["total_decision_ms"],
            replan_ms=[p["frame_to_advice_ms"] for p in report["replans"]],
        )
    checks = {name: audit((folder / name, row), memory=memory) for name, row in rows.items()}
    for table, keys in (
        (rows, ("outcome", "series", "chosen", "completed_with", "forecasts", "writes", "metrics")),
        (checks, ("commands", "raw_sha256", "derived_sha256", "predictions", "replans")),
    ):
        for key in keys:
            if table["before"][key] != table["after"][key]:
                raise ValueError(f"Paired trial changed {key} at {folder}")
    pair = dict(mode=case["mode"], group=case["group"], order=order, checks=checks, **rows)
    save(folder / "pair.json", pair)
    return pair


def summarize(pairs):
    summary = dict(pairs=len(pairs))
    for side in ("before", "after"):
        rows = [pair[side] for pair in pairs]
        alternative = dict(
            completed=sum(row["outcome"] == "success" for row in rows),
            predictions=sum(row["forecasts"] for row in rows),
            commands=sum(row["writes"] for row in rows),
            events=sum(row["events"] for row in rows),
            over_40ms=sum(row["frame_to_advice_ms"] > 40 for row in rows),
            replans=sum(len(row["replan_ms"]) for row in rows),
        )
        for key in (
            "frame_to_advice_ms",
            "decision_ms",
            "forecast_ms",
            "total_decision_ms",
            "fit_ms",
            "wall_ms",
            "replan_ms",
        ):
            values = [t for r in rows for t in r[key]] if key == "replan_ms" else [r[key] for r in rows]
            alternative[key] = np.percentile(values, [50, 95, 100]).tolist() if values else None
        summary[side] = alternative
    summary["faster"] = sum(
        p["after"]["frame_to_advice_ms"] < p["before"]["frame_to_advice_ms"] for p in pairs
    )
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--frozen", type=Path, required=True)
    parser.add_argument("--peer", type=Path, action="append", default=[])
    parser.add_argument("--workers", type=int, choices=range(2, 7), default=6)
    parser.add_argument("--seed", type=int, default=20270828)
    parser.add_argument("--repeats", type=int, default=2)
    args = parser.parse_args()
    if args.repeats <= 0:
        parser.error("Need at least one visit to each case")
    groups = reader(args.frozen / "plan.json")["conditions"]
    memory = reader(args.frozen / "candidate.json")
    cases = [c | dict(mode=m) for c in groups["holdout"] for m in ("cold", "memory")]
    cases.append(strong_push() | dict(mode="review"))
    plan = dict(
        cases=cases,
        seed=args.seed,
        repeats=args.repeats,
        memory=memory["sha256"],
        method=file_digest(Path(__file__)),
        workers=args.workers,
        peers=[str(p) for p in args.peer],
        python=platform.python_version(),
        platform=platform.platform(),
        threads={k: os.environ.get(k) for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")},
    )
    args.output.mkdir(parents=True)
    save(args.output / "plan.json", plan)
    records = []
    vehicles = sorted({c["job"]["state"]["vehicle"] for c in cases})
    with ForecastPool(args.workers, vehicles) as pool:
        for case, folder, order in paired(plan, args.output):
            pair = visit(case, folder, order, memory, pool, args.peer)
            records.append(pair)
            print(len(records), len(cases) * args.repeats, case["mode"], flush=True)
    if len({p[k]["run"] for p in records for k in ("before", "after")}) != 2 * len(records):
        raise ValueError("Unexpected reuse of a run")
    report = dict(worker_setup_ms=pool.setup_ms)
    for mode in ("cold", "memory", "review"):
        report[mode] = summarize([pair for pair in records if pair["mode"] == mode])
    save(args.output / "result.json", report)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
