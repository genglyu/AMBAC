"""Replay saved recovery inputs on new delegated plants. Never edit the source archive."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np

from ..build import write
from ..feedback_flight import predict, rollout
from .archive import check_pair
from .gate import ControlError, file_digest, record_rejection, replay

METRICS = (
    "cutoff_s",
    "target_error_deg",
    "hold_rate_deg_s",
    "joint_drift_deg",
    "hold_position_m",
    "hold_speed_m_s",
    "P_error_Ns",
    "H_error_Nms",
    "work_kJ",
    "fuel_kg",
    "torque_frac",
    "jet_frac",
)


def read(folder, name):
    return json.loads((folder / name).read_text())


def compare(record, old):
    return {k: record[k] - old[k] for k in METRICS if record[k] != old[k]}


def run_one(folder, output, peers):
    dest = output / folder.name
    job = read(folder, "input.json")
    options = dict(disable=read(folder, "disable.json"), timeout=45.0)
    old = read(folder, "feedback.json")
    options["main_delay_s"] = old.get("main_delay_s", 0.0)
    row = dict(
        case=folder.name,
        vehicle=old["vehicle"],
        source={
            k: file_digest(folder / k)
            for k in ("input.json", "disable.json", "feedback.json", "refined.json")
        },
    )
    try:
        first = rollout(job, **options)
        first.save(dest)
        half = predict(job, resolution=2, cut_at=first.report["cutoff_s"], **options)
        write(dest / "refined.json", half.report)
        diffs = compare(first.report, old)
        fine_diffs = compare(half.report, read(folder, "refined.json"))
        original = folder / "flight.npz"
        changed = None
        if original.exists():
            with np.load(original) as saved:
                row["original_arrays"] = len(saved.files)
                row["source"]["flight.npz"] = file_digest(original)
                changed = [
                    k
                    for k in sorted(set(saved.files) | set(first.series))
                    if k not in first.series
                    or k not in saved
                    or not np.array_equal(saved[k], first.series[k])
                ]
        summary = first.report["weftlark"]
        checks = check_pair(dest)
        write(dest / "audit.json", checks)
        for peer in peers:
            replay(dest, peer)
        row.update(
            outcome=summary["outcome"],
            audit=checks["outcome"],
            writes=summary["writes"],
            acknowledgements=summary["acknowledgements"],
            events=summary["events"],
            metric_changes=diffs,
            half_step_changes=fine_diffs,
            changed_arrays=changed,
            passed=summary["outcome"] == checks["outcome"] == "success"
            and not (diffs or fine_diffs or changed)
            and summary["writes"] == summary["acknowledgements"],
        )
    except (ValueError, ArithmeticError, ControlError) as exc:
        record_rejection(dest, exc, job)
        row.update(passed=False, error=str(exc))
    print(folder.name, row["passed"], row.get("error", ""), flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--peer", type=Path, action="append", default=[])
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    folders = sorted(p.parent for p in args.source.glob("*/input.json"))
    if not folders or args.workers < 1:
        parser.error("Need archived recovery inputs and at least one worker")
    dest = args.output.resolve()
    if dest.is_relative_to(args.source.resolve()):
        parser.error("Choose a new folder outside the original archive")
    dest.mkdir(parents=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(partial(run_one, output=dest, peers=args.peer), folders))
    totals = dict(
        cases=len(rows),
        passed=sum(r["passed"] for r in rows),
        original_series=sum(r.get("changed_arrays") is not None for r in rows),
        original_arrays=sum(r.get("original_arrays", 0) for r in rows),
        verified=sum(r.get("outcome") == r.get("audit") == "success" for r in rows),
        **{k: sum(r.get(k, 0) for r in rows) for k in ("writes", "acknowledgements", "events")},
    )
    write(
        dest / "results.json", dict(totals=totals, peers=[file_digest(p) for p in args.peer], cases=rows)
    )
    print(totals)
    if totals["passed"] != len(rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
