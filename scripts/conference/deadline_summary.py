"""Check every triplet. Compare paired outcomes at two step sizes, one vote per task."""

from collections import Counter

import numpy as np
from scipy.stats import binomtest

from scripts.conference import (
    deadline,
    ranking_summary,
    recovery_summary,
    rollout_summary,
    sampling_summary,
)
from scripts.conference import optical_summary as opt

SCHEMA = "ambac.deadline/1"
TAG = "deadline_test"
BOOTSTRAP_SEED = 20280716
DRAWS = 20000


def paired(values, strata):
    """Resample task differences within each vehicle and damage/load cell."""
    if not values or len(values) != len(strata) or not set(values) <= {-1, 0, 1}:
        raise ValueError("Expected one signed difference per matched task")
    counts = Counter(values)
    different = counts[1] + counts[-1]
    rng = np.random.default_rng(BOOTSTRAP_SEED)
    draws = np.zeros(DRAWS, dtype=np.int64)
    for label in sorted(set(strata)):
        cell = [v for v, t in zip(values, strata, strict=True) if t == label]
        probs = np.bincount(np.array(cell) + 1, minlength=3) / len(cell)
        b = rng.multinomial(len(cell), probs, size=DRAWS)
        draws += b[:, 2] - b[:, 0]
    n = len(values)
    return dict(
        gained=counts[1],
        lost=counts[-1],
        n=n,
        delta=sum(values) / n,
        percentile95=(np.percentile(draws, [2.5, 97.5]) / n).tolist(),
        exact_p=float(binomtest(counts[1], different).pvalue) if different else 1.0,
    )


def success(pair):
    return opt.outcome(pair) == "success"


def effects(tasks, left, right):
    out = {}
    for label, metric in [("timely", opt.timed), ("passed", success)]:
        values = [int(metric(t[right])) - int(metric(t[left])) for t in tasks]
        info = [t[left][0] for t in tasks]
        strata = [(r["vehicle"], r["group"]) for r in info]
        changes = [
            dict(case=r["case"], vehicle=r["vehicle"], group=r["group"], delta=v)
            for r, v in zip(info, values, strict=True)
            if v
        ]
        out[label] = dict(**paired(values, strata), changes=changes)
    return out


def counts(pairs):
    return dict(
        tasks=len(pairs),
        passed=sum(map(success, pairs)),
        timely=sum(map(opt.timed, pairs)),
        outcomes=dict(Counter(opt.outcome(p) for p in pairs)),
    )


def summarize(pairs):
    vehicles = sorted({p[0]["vehicle"] for p in pairs})
    return dict(
        **counts(pairs),
        by_vehicle={v: counts([p for p in pairs if p[0]["vehicle"] == v]) for v in vehicles},
    )


def common_stats(tasks, mode):
    out = {}
    for i, step in enumerate(["5000", "2500"]):
        rows = [t[mode][i] for t in tasks]
        out[step] = dict(
            **ranking_summary.describe(rows),
            frame_to_advice_ms=opt.distribution(r["frame_to_advice_ms"] for r in rows),
        )
    return out


def report(name, record):
    pairs = recovery_summary.checked_pairs(deadline, name, record)
    tasks = [{} for _ in range(deadline.COUNT)]
    for p in pairs:
        tasks[p[0]["case"]][p[0]["mode"]] = p
    if any(set(t) != set(deadline.MODES) for t in tasks):
        raise ValueError("Missing method in triplet")
    common = [t for t in tasks if all(success(q) for q in t.values())]
    arms = {}
    for key, l, r in [
        ("comparison", "shared", "due"),
        ("original", "shared", "learned"),
        ("networks", "learned", "due"),
    ]:
        contrast = recovery_summary.contrast(pairs, l, r)
        arms[key] = dict(**contrast, effects=effects(tasks, l, r))
    methods = {}
    for m in deadline.MODES:
        summary = summarize([t[m] for t in tasks])
        summary["common"] = common_stats(common, m)
        if m != "shared":
            steps = rollout_summary.match(pairs, "shared", m)
            summary["ordering"] = {
                k: ranking_summary.detail(rows, deadline.guide(m)) for k, rows in steps.items()
            }
        methods[m] = summary
    return dict(
        tasks=len(tasks),
        runs=len(record["results"]),
        methods=methods,
        common=len(common),
        **arms,
        bootstrap=dict(
            seed=BOOTSTRAP_SEED, draws=DRAWS, strata=["vehicle", "group"], unit="case", confidence=0.95
        ),
    )


def read_record(name, base=recovery_summary.DATA):
    return recovery_summary.read_record(name, base, tag=TAG, schema=SCHEMA)


if __name__ == "__main__":
    sampling_summary.aggregate(__doc__, deadline, SCHEMA, TAG, report)
