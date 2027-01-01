"""Recompute complete adaptive decisions before comparing them to the original journals."""

import argparse
import gzip
import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.adaptive.reconstruction import derive, load_channels
from ambac.twin.control.gate import digest, file_digest, series_digest
from ambac.twin.control.packet import torque_values, words


def read(path):
    return json.loads(path.read_text())


def recordings(folder):
    runs = read(folder / "runs.json")
    if (folder / "training.json").is_file():
        for i, row in enumerate(read(folder / "training.json")):
            yield folder / f"practice-{i:03d}", row
        counters = Counter()
        if (folder / "refined.json").is_file():
            runs += read(folder / "refined.json")
        for row in runs:
            mode = row["method"]
            yield folder / f"held-{counters[mode]:03d}-{mode}", row
            counters[mode] += 1
    elif (folder / "case-000").is_dir():
        counters = Counter()
        for row in runs:
            mode = row["method"]
            yield folder / f"case-{counters[mode]:03d}" / mode, row
            counters[mode] += 1
    else:
        for i, row in enumerate(runs):
            yield folder / f"trial-{i:03d}", row


def check_commands(result, log, run):
    """Check exact floating proposals, wire values, and associated commits separately."""
    times, torque = result.arrays["at_ns"], result.arrays["tau_Nm"]
    count = 0
    pending = None
    with gzip.open(log, "rb") as f:
        next(f)  # Header, checked through the archived digest in audit().
        for line in f:
            row = json.loads(line)
            event = row["packet"]["event"]
            if event["op"] not in ("propose", "commit"):
                continue
            if (
                row["packet"]["run"] != run
                or count >= len(times)
                or int(event["at_ns"]) != times[count]
                or event["seq"] != count + 1
            ):
                raise ValueError("Wrong decision time or run")
            if event["op"] == "propose":
                data = row["data"]
                expected = words(data) + torque_values(torque[count])
                if (
                    pending is not None
                    or data["phase"] != result.phase(count)
                    or not np.array_equal(data["tau_Nm"], torque[count])
                    or event["values"] != expected
                ):
                    raise ValueError("Different nominal-slot torque")
                pending = expected
            else:
                write = row["reply"]["result"]["write"]
                if pending is None or write["seq"] != count + 1 or write["values"] != pending:
                    raise ValueError("Different committed command")
                pending = None
                count += 1
    if pending is not None or count != len(times):
        raise ValueError("Missing committed proposal")
    return count


def audit(entry, *, memory, adviser=None):
    folder, row = entry
    run = row["run"]
    mode = row["method"]
    summary = dict(run=run, folder=str(folder), method=mode, outcome=row["outcome"])
    if row["outcome"] == "unknown":
        log = folder / "rejected" / run / "weftlark.jsonl.gz"
        if file_digest(log) != row["evidence"] or (folder / "feedback.json").exists():
            raise ValueError("Unexpected incomplete evidence")
        return summary | dict(reconstructed=False, reason="incomplete")
    job, raw = load_channels(folder)
    candidate = memory if row.get("with_memory", mode in {"memory", "refined", "fixed"}) else None
    result = derive(
        job,
        raw,
        memory=candidate,
        reference=mode == "nominal",
        fixed_probes=mode == "fixed",
        probe_profile=row.get("probe_profile", "standard"),
        adviser=adviser,
        common=mode == "common",
    )
    # Read stored decisions, estimates and commands only after producing all outputs.
    report = read(folder / "adaptation.json")
    plan = read(folder / "forecast.json")
    feedback = read(folder / "feedback.json")
    if result.previews != [s["preview"] for s in feedback if "preview" in s]:
        raise ValueError("Different short-horizon optical correction")
    log = folder / "weftlark.jsonl.gz"
    estimate = {k: v for k, v in report["estimate"].items() if k != "fit_ms"}
    if (
        result.selected != report["selected"]
        or result.adviser != report.get("adviser")
        or result.adviser != plan["snapshot"].get("adviser")
        or result.excitation != report.get("excitation")
        or result.estimate != estimate
        or result.final_estimate != report.get("final_estimate", result.final_estimate)
        or result.reviews != report["load_reviews"]
        or report["weftlark"]["run"] != run
        or file_digest(log) != row["evidence"]
    ):
        raise ValueError(f"Decision or archive mismatch at {folder}")
    if (
        len(result.replans) != len(report.get("replans", []))
        or len(result.replans) != len(plan.get("replans", []))
        or result.phase(len(result.arrays["at_ns"]) - 1)
        != report.get("completed_with", report["selected"])
    ):
        raise ValueError("Different transfer plan")
    forecasts = [(result.predictions, plan)]
    for item, revised, logged in zip(
        result.replans, plan.get("replans", []), report.get("replans", []), strict=True
    ):
        if item["estimate"] != revised["snapshot"]["estimate"] or any(
            item[k] != revised[k] or item[k] != logged[k]
            for k in ("at_ns", "trigger", "selected", "proposal_offset")
        ):
            raise ValueError("Different replanning decision")
        forecasts.append((item["predictions"], revised))
    for actual, expected_plan in forecasts:
        predictions = expected_plan["predictions"]
        keys = [
            item["candidate"] + ("@" + item["condition"] if mode == "common" else "")
            for item in predictions
        ]
        if list(actual) != keys:
            raise ValueError("Different candidate list")
        ignore = {"branch"} if mode == "common" else {"candidate", "condition", "branch"}
        for key, saved in zip(keys, predictions, strict=True):
            expected = {k: v for k, v in saved.items() if k not in ignore}
            if actual[key] != expected:
                raise ValueError("Different isolated prediction")
    for key in ("estimated_qpos", "estimated_qvel", "accel_error_m_s2"):
        if not np.array_equal(result.arrays[key], [sample[key] for sample in feedback]):
            raise ValueError("Different local state or innovation")
    count = check_commands(result, log, run)
    return summary | dict(
        reconstructed=True,
        commands=count,
        predictions=sum(len(branches) for branches, _ in forecasts),
        replans=len(result.replans),
        reviews=len(result.reviews),
        raw_sha256=digest([job, raw]),
        derived_sha256=series_digest(result.arrays),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--frozen", type=Path, required=True)
    p.add_argument("--additional", type=Path, action="append", default=[])
    p.add_argument("--workers", type=int, default=1)
    args = p.parse_args()
    memory = read(args.frozen / "candidate.json")
    groups = [args.frozen, *args.additional]
    rows = [e for path in groups for e in recordings(path)]
    if not rows or len({e["run"] for _, e in rows}) != len(rows):
        p.error("Missing or repeated runs")
    args.output.mkdir(parents=True)
    with ProcessPoolExecutor(args.workers) as pool:
        reports = []
        for report in pool.map(partial(audit, memory=memory), rows, chunksize=4):
            reports.append(report)
            if len(reports) % 100 == 0:
                print(len(reports), len(rows), flush=True)
    totals = dict(
        runs=len(rows),
        memory=memory["sha256"],
        reconstructed=dict(Counter(r["outcome"] for r in reports if r["reconstructed"])),
        incomplete=sum(not r["reconstructed"] for r in reports),
        **{
            k: sum(r.get(k, 0) for r in reports)
            for k in ("commands", "predictions", "reviews", "replans")
        },
    )
    write(args.output / "runs.json", reports)
    write(args.output / "result.json", totals)
    print(json.dumps(totals, indent=2))


if __name__ == "__main__":
    main()
