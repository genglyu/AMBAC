"""Compact, checked comparisons for the frozen AMBAC adviser models."""

import argparse
import csv
from collections import Counter
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from scripts.study.adaptive_advisers import summarize
from scripts.study.adaptive_control import FAMILIES
from scripts.study.adaptive_fit import disjoint, read

METRICS = ("actual_score", "positive_work_J", "torque_frac", "joint_travel_rad", "cutoff_s")
BOOTSTRAP = 20271011


def matched(runs, name):
    """Independent task draws only. A pair always shares its goal and measurements."""
    values = []
    groups = []
    for r in runs:
        a, b = r["full"], r[name]
        if a["group"] != b["group"] or a["family"] != b["family"]:
            raise ValueError("Different cases in pair")
        if not b["with_memory"] and a.get("observations") != b.get("observations"):
            raise ValueError("Different observations in pair")
        if a["outcome"] == b["outcome"] == "success":
            values.append([[x.get(k, x["metrics"].get(k)) for k in METRICS] for x in (a, b)])
            groups.append(a["family"])
    if not groups:
        return None
    values = np.array(values)
    groups = np.asarray(groups)
    count = 10000
    # Same draws across methods when their successful task sets agree.
    rng = np.random.default_rng(BOOTSTRAP)
    totals = np.zeros((count, 2, len(METRICS)))
    families = {}
    for family in FAMILIES:
        v = values[groups == family]
        if not len(v):
            continue
        families[family] = dict(pairs=len(v), means=v.mean(0).tolist())
        for start in range(0, count, 250):
            indices = rng.integers(len(v), size=(250, len(v)))
            totals[start : start + 250] += v[indices].sum(1)
    ratios = totals[:, 1] / totals[:, 0] - 1
    score = values[:, :, 0]
    delta = score[:, 1] - score[:, 0]
    return dict(
        paired_success=len(values),
        metrics=METRICS,
        mean=values.mean(0).tolist(),
        fraction=(values.sum(0)[1] / values.sum(0)[0] - 1).tolist(),
        interval=np.percentile(ratios, [2.5, 97.5], axis=0).tolist(),
        seed=BOOTSTRAP,
        draws=count,
        reduced=int((delta < -1e-9).sum()),
        increased=int((delta > 1e-9).sum()),
        same=int((abs(delta) <= 1e-9).sum()),
        by_family=families,
    )


def summarize_folder(folder, *, interval=False):
    plan = read(folder / "plan.json")
    runs = read(folder / "runs.json")
    original = read(folder / "result.json")
    conditions = plan["conditions"]
    if not len(conditions) == len(runs) == len(plan["orders"]):
        raise ValueError("Wrong number of conditions")
    if len({c["group"] for c in conditions}) != len(runs):
        raise ValueError("Repeated physical task")
    seen = set()
    counts = Counter()
    for i, (block, c) in enumerate(zip(runs, conditions, strict=True)):
        if list(block) != plan["orders"][i] or set(block) != set(original):
            raise ValueError("Unexpected method or visit order")
        for name, r in block.items():
            check = r["rebuild"]
            if (
                r["group"] != c["group"]
                or r["family"] != c["family"]
                or r["index"] != i
                or r["method"] != name
                or r["run"] in seen
                or check["run"] != r["run"]
                or check["outcome"] != r["outcome"]
                or check["reconstructed"] != (r["outcome"] != "unknown")
            ):
                raise ValueError("Missing, duplicate or inconsistent trial")
            seen.add(r["run"])
            counts[r["outcome"]] += 1
            for k in ("events", "writes"):
                counts[k] += r[k]
            if check["reconstructed"]:
                if check["commands"] != r["writes"] or check["predictions"] != r["forecasts"]:
                    raise ValueError("Incomplete independent reconstruction")
                for k in ("commands", "predictions", "reviews", "replans"):
                    counts[k] += check[k]
    if original != {k: summarize(runs, k) for k in original}:
        raise ValueError("Metrics differ from primary report")
    report = dict(
        population=plan["population"],
        seed=plan["seed"],
        order=plan["order_seed"],
        step_us=plan["step_us"],
        workers=plan["workers"],
        runs=len(seen),
        totals=dict(counts),
        families=dict(Counter(c["family"] for c in conditions)),
        inputs=digest(conditions),
        trials=file_digest(folder / "runs.json"),
        models=plan["models"],
        protocol_peers=len(plan["peers"]),
        training=plan["training"],
        source=plan["method"],
        summary=original,
    )
    if interval:
        report["paired"] = {k: matched(runs, k) for k in original if k != "full"}
    return report, conditions, runs


def refinement(first, second):
    if len(first) != len(second):
        raise ValueError("Not a refinement of the same study")
    common = second[0].keys()
    count = {name: Counter() for name in common}
    for a, b in zip(first, second, strict=True):
        for name in common:
            if a[name]["group"] != b[name]["group"]:
                raise ValueError("Unpaired integration steps")
            for k in ("outcome", "chosen", "completed_with"):
                count[name][k] += int(a[name].get(k) == b[name].get(k))
    return {k: dict(c) for k, c in count.items()}


def portable(rows, path):
    fields = [
        "index",
        "family",
        "method",
        "outcome",
        "chosen",
        "completed_with",
        "forecasts",
        "revisions",
        "generated",
        "frame_to_advice_ms",
        "proposal_ms",
        *METRICS,
    ]
    with path.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        for block in rows:
            for method, row in sorted(block.items()):
                values = row | row.get("metrics", {})
                if values["method"] != method:
                    raise ValueError("Inconsistent method")
                writer.writerow({k: values.get(k) for k in fields})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    for name in ("new", "half", "transfer", "wide", "time", "replication"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    report = {}
    samples = {}
    independent = []
    for name in ("new", "half", "transfer", "wide", "time", "replication"):
        folder = getattr(args, name)
        info, conditions, rows = summarize_folder(folder, interval=name in ("new", "replication"))
        if name == "half":
            if (
                info["inputs"] != report["new"]["inputs"]
                or info["step_us"] * 2 != report["new"]["step_us"]
            ):
                raise ValueError("Different refinement conditions")
        else:
            for previous in independent:
                disjoint(conditions, previous)
            independent.append(conditions)
        if name != "new" and info["training"] != report["new"]["training"]:
            raise ValueError("Weights changed across trials")
        samples[name] = rows
        report[name] = info
        print(name, info["totals"])
    report["refinement_matches"] = refinement(samples["new"], samples["half"])
    for name in ("new", "replication", "time"):
        portable(samples[name], args.output / (name + ".csv"))
    write(args.output / "evaluation.json", report)


if __name__ == "__main__":
    main()
