"""Audit and summarize paired probe trials, keeping repeated readings together."""

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from scripts.study.adaptive_fit import disjoint
from scripts.study.moving_probe import MODES, examples

LABELS = (
    "probe_J",
    "total_J",
    "torque_frac",
    "joint_travel_rad",
    "cutoff_s",
    "force_fraction",
    "forecasts",
    "decision_ms",
)
COMPARISONS = (
    ("standard", "observe"),
    ("standard", "vary"),
    ("vary", "generate"),
    ("original", "generate"),
)


def read(p):
    return json.loads(p.read_text())


def costs(r):
    m = r["metrics"]
    values = [
        r["probe_J"],
        m["positive_work_J"],
        m["torque_frac"],
        m["joint_travel_rad"],
        m["cutoff_s"],
        r["force_fraction"],
        r["forecasts"],
        r["decision_ms"],
    ]
    if values[1] < values[0] - 1e-8 or not np.isfinite(values).all():
        raise ValueError("Invalid probe or trajectory costs")
    return values


def compare(rows, first, second, *, independent):
    paired = [(r[first], r[second]) for r in rows]
    passed = np.array([[x["outcome"] == "success" for x in pair] for pair in paired])
    a, b = passed.T
    subset = [[costs(x), costs(y)] for (x, y), both in zip(paired, a & b, strict=True) if both]
    values = np.asarray(subset)
    summary = dict(
        first=first,
        second=second,
        both=int(sum(a & b)),
        only_first=int(sum(a & ~b)),
        only_second=int(sum(b & ~a)),
        neither=int(sum(~a & ~b)),
    )
    if not subset:
        return summary
    means = values.mean(axis=0)
    summary["mean"] = {
        label: dict(first=x, second=y, relative_percent=(y / x - 1) * 100 if x > 0 else None)
        for label, x, y in zip(LABELS, *means, strict=True)
    }
    if independent and len(subset) > 1:
        # Resample a complete pair together, not individual sensor frames.
        rng = np.random.default_rng(20271023)
        indices = rng.integers(len(values), size=(4000, len(values)))
        boot = np.stack([values[i].mean(axis=1) for i in np.array_split(indices, 20)]).reshape(
            4000, 2, -1
        )
        changes = (boot[:, 1] / boot[:, 0] - 1) * 100
        for label, limits in zip(LABELS, np.percentile(changes, [2.5, 97.5], axis=0).T, strict=True):
            summary["mean"][label]["percentile95"] = limits.tolist()
    return summary


def validate(plan, rows, known):
    count = len(rows) - 1 if plan["population"] == "exception" else len(rows) // 2
    methods = plan["methods"]
    conditions = list(examples(plan["population"], count, plan["seed"]))
    if plan["conditions"] != conditions or len(conditions) != len(rows):
        raise ValueError("Condition does not match generation seed")
    for i, (row, case) in enumerate(zip(rows, conditions, strict=True)):
        if list(row) != plan["orders"][i] or set(row) != set(methods):
            raise ValueError("Plan order mismatch")
        for k, r in row.items():
            reconstruction = r["rebuild"]
            if (
                r["index"] != i
                or r["method"] != k
                or r["family"] != case["family"]
                or r["group"] != case["group"]
                or r["run"] in known
                or r["run"] != reconstruction["run"]
                or r["outcome"] not in ("success", "failure", "unknown")
                or reconstruction["outcome"] != r["outcome"]
                or (r["outcome"] != "unknown") != reconstruction["reconstructed"]
                or MODES[k][0] != r["probe_profile"]
                or not np.isclose(plan["step_us"] * 1e-6, r["step_s"])
            ):
                raise ValueError("Incomplete or inconsistent record")
            if reconstruction["reconstructed"] and reconstruction["commands"] != r["writes"]:
                raise ValueError("Unmatched actuation")
            known.add(r["run"])


def entry(label, key, r):
    complete = r["rebuild"]["reconstructed"]
    fields = dict(
        population=label,
        index=r["index"],
        method=key,
        family=r["family"],
        missing=r["missing"],
        motion=r["motion"],
        noise=r["factor"],
        outcome=r["outcome"],
        reason=r["reason"] if r["outcome"] != "success" else "",
        writes=r["writes"],
        reproduced=complete,
    )
    row = {k: None for k in LABELS}
    if complete:
        row.update(zip(LABELS, costs(r), strict=True))
    return fields | row


def summarize(plan, rows):
    records = [r for row in rows for r in row.values()]
    methods = {}
    for k in plan["methods"]:
        scores = [r[k] for r in rows]
        complete = [r for r in scores if r["outcome"] == "success"]
        stats = dict(
            outcomes=dict(Counter(r["outcome"] for r in scores)),
            causes=dict(Counter(str(r["reason"]) for r in scores if r["outcome"] != "success")),
            probe_ticks=dict(Counter(str(r["probe_ticks"]) for r in complete)),
        )
        if complete:
            stats.update(
                median_k_pct=float(
                    np.median([abs(r["final_k"] / r["true_k"] - 1) * 100 for r in complete])
                ),
                median_d_abs=float(np.median([abs(r["final_d"] - r["true_d"]) for r in complete])),
                p95_force_pct=float(np.percentile([r["force_fraction"] * 100 for r in complete], 95)),
                p50_decision_ms=float(np.median([r["decision_ms"] for r in complete])),
            )
        methods[k] = stats
    return dict(
        population=plan["population"],
        seed=plan["seed"],
        step_us=plan["step_us"],
        scenarios=len({r["group"] for r in plan["conditions"]}),
        conditions=len(rows),
        trials=len(records),
        plan_sha256=digest(plan),
        evidence_sha256=digest([r["evidence"] for r in records]),
        writes=sum(r["writes"] for r in records),
        events=sum(r["events"] for r in records),
        reconstructed=sum(r["rebuild"]["reconstructed"] for r in records),
        matched_commands=sum(r["rebuild"].get("commands", 0) for r in records),
        methods=methods,
        pairs=[
            compare(rows, x, y, independent=plan["population"] != "exception")
            for x, y in COMPARISONS
            if {x, y} <= rows[0].keys()
        ],
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    for name in ("diagnostic", "refinement", "radial", "other", "weak"):
        p.add_argument("--" + name, type=Path, required=True)
    p.add_argument("--exclude", type=Path, action="append", default=[])
    a = p.parse_args()
    a.output.mkdir(exist_ok=True, parents=True)
    known = set()
    previous = [read(f / "plan.json")["conditions"] for f in a.exclude]
    tables, reports = [], {}
    for label in ("diagnostic", "refinement", "radial", "other", "weak"):
        root = getattr(a, label)
        plan, rows = (read(root / (k + ".json")) for k in ("plan", "runs"))
        validate(plan, rows, known)
        if label == "diagnostic":
            model = plan["model"]
            method = plan["method"]
            targets = plan["conditions"]
            outcomes = [[r[k]["outcome"] for k in plan["methods"]] for r in rows]
        elif label == "refinement":
            if (
                targets != plan["conditions"]
                or plan["step_us"] * 2 != reports["diagnostic"]["step_us"]
                or outcomes != [[r[k]["outcome"] for k in plan["methods"]] for r in rows]
            ):
                raise ValueError("Step-sensitive outcomes")
        else:
            if label != plan["population"]:
                raise ValueError("Unexpected scenario family")
            for group in previous:
                disjoint(plan["conditions"], group)
            previous.append(plan["conditions"])
        if method != plan["method"] or model != plan["model"]:
            raise ValueError("Unfrozen comparison")
        reports[label] = summarize(plan, rows)
        tables.extend(entry(label, key, block[key]) for block in rows for key in plan["methods"])
    with (a.output / "moving.csv").open("w") as f:
        w = csv.DictWriter(f, fieldnames=list(tables[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(tables)
    write(
        a.output / "moving.json",
        dict(
            experiment=method,
            summary=file_digest(Path(__file__)),
            model=model,
            checked_groups=[digest(group) for group in previous[: len(a.exclude)]],
            groups=reports,
        ),
    )


if __name__ == "__main__":
    main()
