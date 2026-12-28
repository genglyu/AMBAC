"""Numerical tables for the five-model transfer report.

Each comparison reports the entire denominator plus medians on jointly
successful pairs. Failure is never assigned a cost or silently dropped.
Run timing separately on an otherwise idle machine.
"""

import argparse
from collections import Counter

import numpy as np

from .build import write
from .design_data import ORDER
from .ms_model import FOLDER
from .ms_placement import EXTENDED, GUIDANCE, VARIANTS
from .ms_placement import OUT as BRACKET
from .ms_trials import OUT, PRIMARY, archive, read
from .state_study import bench, write_rows

METRICS = ("cutoff_s", "fuel_kg", "work_kJ", "peak_offset_m", "score")
PAIRS = (
    ("legacy", "ports"),
    ("ports", "full"),
    ("legacy", "full"),
    ("full", "corrected"),
    ("corrected_old", "corrected_ports"),
    ("corrected_ports", "corrected"),
    ("corrected_old", "corrected"),
    ("full", "steered"),
    ("steered", "slewing"),
    ("full", "drums"),
    ("corrected_arm_box", "corrected"),
)


def med(rows, k):
    return float(np.median([r[k] for r in rows])) if rows else None


def summary(name, family, records):
    ok = [r for r in records if r["passed"]]
    return dict(
        variant=name,
        family=family,
        total=len(records),
        passed=len(ok),
        failed=" ".join(r["id"] for r in records if not r["passed"]),
        **{"median_" + k: med(ok, k) for k in METRICS},
        episodes=sum(r["episodes"] for r in ok),
        contact_Ns=sum(r["normal_Ns"] for r in ok),
        retries=sum(r.get("reserve_retries", 0) for r in ok),
        worst_error_deg=max((max(r["target_error_deg"], r["half_error_deg"]) for r in ok), default=None),
        worst_speed_m_s=max((max(r["hold_speed_m_s"], r["half_speed_m_s"]) for r in ok), default=None),
    )


def pair(a, b, left, right, family):
    table = {r["id"]: r for r in right}
    paired = [(r, table[r["id"]]) for r in left if r["id"] in table]
    if not paired:
        return None
    both = [(u, v) for u, v in paired if u["passed"] and v["passed"]]
    improved = [v["id"] for u, v in paired if not u["passed"] and v["passed"]]
    regressed = [v["id"] for u, v in paired if u["passed"] and not v["passed"]]
    row = dict(
        baseline=a,
        variant=b,
        family=family,
        total=len(paired),
        joint_success=len(both),
        left_pass=sum(u["passed"] for u, _ in paired),
        right_pass=sum(v["passed"] for _, v in paired),
        recovered=" ".join(improved),
        regressed=" ".join(regressed),
    )
    for k in METRICS:
        if not both:
            continue
        X = np.array([[u[k], v[k]] for u, v in both])
        delta = X[:, 1] - X[:, 0]
        row.update(
            {
                "old_" + k: float(np.median(X[:, 0])),
                "new_" + k: float(np.median(X[:, 1])),
                "median_delta_" + k: float(np.median(delta)),
                "mean_delta_" + k: float(np.mean(delta)),
                "lower_" + k: int((delta < -1e-6).sum()),
                "higher_" + k: int((delta > 1e-6).sum()),
            }
        )
    return row


def transfers():
    datasets = {k: read(OUT / (k + ".json")) for k in PRIMARY}
    datasets.update(
        archive=[dict(r, family=r["key"]) for r in archive()],
        holdout=read(FOLDER / "holdout" / "summary.json"),
        validation=read(FOLDER / "validation" / "summary.json"),
    )
    totals = []
    paired = []
    for family in ("all", *ORDER):
        sel = {
            k: [r for r in data if r["family"] == family or family == "all"]
            for k, data in datasets.items()
        }
        for name, items in sel.items():
            if items:
                totals.append(summary(name, family, items))
        for a, b in PAIRS + (("archive", "corrected_matched"),):
            record = pair(a, b, sel[a], sel[b], family)
            if record:
                paired.append(record)
    write_rows("outcomes", totals, FOLDER)
    write_rows("paired", paired, FOLDER)
    for v in totals:
        if v["family"] == "all":
            print(v["variant"], v["passed"], "/", v["total"], v["episodes"], v["retries"])
    shape = read(FOLDER / "ambac" / "guarded_summary.json")
    shapes = []
    for k in ORDER:
        for mode in ("legacy", "ports", "replay", "resolved"):
            subset = [r for r in shape if r["family"] == k and r["mode"] == mode]
            passed = [r for r in subset if r["passed"]]
            big = next(r for r in subset if r["angle_deg"] == 30)
            shapes.append(
                dict(
                    family=k,
                    mode=mode,
                    total=len(subset),
                    passed=len(passed),
                    forward_rejections=sum(r["reason"].startswith("forward:") for r in subset),
                    median_1deg_s=med([r for r in passed if r["angle_deg"] == 1], "time_s"),
                    large_pass=big["passed"],
                    large_reason=big["reason"],
                    large_s=big.get("time_s"),
                    large_deg=big.get("error_deg"),
                    large_work_kJ=big.get("work_kJ"),
                    loops=big.get("repeats", 0),
                    large_margin=big.get("margin"),
                )
            )
    write_rows("shape", shapes, FOLDER)
    return totals


def placement(*, guidance=False):
    root = EXTENDED if guidance else BRACKET
    variants = GUIDANCE if guidance else VARIANTS
    samples = ("archive", "fresh", "replication", "all")
    comparisons = (
        ("baseline", "bracket"),
        ("bracket", "unmask_one"),
        ("bracket", "unmask"),
        ("unmask_one", "unmask"),
        ("baseline", "unmask"),
    )
    if guidance:
        samples = ("known", "independent", "all")
        comparisons = (("unmask", "replan"), ("unmask", "balanced"), ("replan", "balanced"))

    def eligible(row, sample):
        return (
            sample == "all"
            or row["sample"] == sample
            or (sample == "known" and row["sample"] != "independent")
        )

    tables = {}
    totals = []
    pairs = []
    for k in variants:
        rows = read(root / (k + ".json"))
        probes = read(root / (k + "_skin.json"))
        bad = Counter(r["id"] for r in probes if r["hits"])
        assert Counter(p["id"] for p in probes) == Counter({r["id"]: 2 for r in rows if r["passed"]})
        for r in rows:
            r["blocked_on_skin"] = r["id"] in bad
        tables[k] = rows
        for sample in samples:
            selected = [r for r in rows if eligible(r, sample)]
            ids = {r["id"] for r in selected}
            checked = [r for r in probes if r["id"] in ids]
            ok = [r for r in selected if r["passed"] and not r["blocked_on_skin"]]
            result = summary(k, sample, selected)
            result.update(
                skin_checks=sum(c["checks"] for c in checked),
                skin_hits=sum(c["hits"] for c in checked),
                blocked=" ".join(r["id"] for r in selected if r["blocked_on_skin"]),
                passed_and_clear=len(ok),
                median_search_ms=med(ok, "search_ms"),
            )
            if guidance:
                result.update(
                    paired_shoulders=sum(r["paired"] for r in ok),
                    rechecks=sum(r["rechecks"] for r in ok),
                    replans=sum(r["replans"] for r in ok),
                    worst_recheck_ms=max((r["worst_recheck_ms"] for r in ok), default=None),
                )
            print(k, sample, len(ok), "/", len(selected))
            totals.append(result)
    for sample in samples:
        # Successful dynamics with a blocked plume is not a geometric success.
        sel = {
            k: [
                dict(r, passed=r["passed"] and not r["blocked_on_skin"])
                for r in items
                if eligible(r, sample)
            ]
            for k, items in tables.items()
        }
        for a, b in comparisons:
            pairs.append(pair(a, b, sel[a], sel[b], sample))
    write_rows("outcomes", totals, root)
    write_rows("paired", pairs, root)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--group", choices=("all", "transfer", "placement", "timing", "guidance"), default="all"
    )
    p.add_argument("--repeats", type=int, default=2)
    a = p.parse_args()
    if a.repeats < 1:
        p.error("Repetitions must be positive")
    if a.group in ("transfer", "all"):
        transfers()
    if a.group in ("placement", "all"):
        placement()
    if a.group in ("guidance", "all"):
        placement(guidance=True)
    if a.group in ("timing", "all"):
        root = OUT / "corrected"
        bench(a.repeats, root=root, cases=read(OUT / "corrected.json"))
        write(FOLDER / "timing.json", read(root / "timing.json"))


if __name__ == "__main__":
    main()
