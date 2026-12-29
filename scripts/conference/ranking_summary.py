"""Compare two permutations of the same five starts. Recompute every recorded score."""

import numpy as np

from ambac.twin.control.adaptive import ranker
from ambac.twin.control.adaptive.execution import parse
from ambac.twin.control.adaptive.neighbour import ADDITIONAL
from ambac.twin.control.adaptive.path import DIRECTIONS
from ambac.twin.control.gate import digest
from scripts.conference import (
    optical_summary,
    ranking,
    recovery_summary,
    rollout_summary,
    sampling_summary,
)

SCHEMA = "ambac.ranking/1"
TAG = "ranking"


def orders(r):
    name, initial, target, _ = parse(r["request"])
    turn = (initial.inv() * target).as_rotvec(degrees=True)
    (side,) = r["missing"]
    book = ranking.guide("learned")
    eligible = {i for k, s, i, *_ in book.strokes if k == name and s == side}
    scores = DIRECTIONS @ turn
    best = int(np.argmax(scores))
    nearest = [best] + [
        int(i) for i in np.argsort(-scores, kind="stable") if i in eligible and i != best
    ][:ADDITIONAL]
    x = ranker.features(book.strokes, name, side, r["inferred_loss"], r["payload_kg"], turn, nearest)
    y = ranker.evaluate(dict(zip(ranker.SHAPES, book.ranker.parameters, strict=True)), x)
    p = np.round(ranker.priority(y), 8)
    if len(nearest) != 5 or r["ranking"] != dict(
        inputs=digest(x.tolist()), directions=nearest, scores=p.tolist()
    ):
        raise ValueError("Unexpected scores or input features")
    return nearest, [nearest[j] for j in np.argsort(-p, kind="stable")]


def check_prefix(row, order):
    visited = [q["direction"] for q in row["lookups"]]
    if visited != order[: len(visited)] or not visited or not row["used_shape"]:
        raise ValueError("Candidate not examined in declared order")
    if any(m["outcome"] == "success" for q in row["lookups"][:-1] for m in q["reviews"]):
        raise ValueError("Continued after the first feasible branch")
    if row["direction"] != visited[-1]:
        raise ValueError("Different branch selected")


def describe(rows):
    t = [len(r["lookups"]) for r in rows]
    return dict(
        starts=sum(t),
        first=t.count(1),
        top2=sum(q <= 2 for q in t),
        rollouts=sum(r["unique_shapes"] for r in rows),
        cutoff_s=optical_summary.distribution(r["measurements"]["cutoff_s"] for r in rows),
    )


def detail(rows):
    complete = []
    changed = 0
    for left, right in rows:
        if right["outcome"] == "unknown":
            if "ranking" in right:
                raise ValueError("Rejected lookup unexpectedly has a selected shape")
            continue
        a, b = orders(right)
        check_prefix(right, b)
        if left["outcome"] == "unknown":
            continue
        check_prefix(left, a)
        if any(left[k] != right[k] for k in ("part", "missing", "inferred_loss", "payload_kg")):
            raise ValueError("Ordering changed the estimate")
        changed += int(a[0] != b[0])
        complete.append((left, right))
    return dict(
        time=rollout_summary.timing(rows),
        paired=len(complete),
        changed_first=changed,
        changed_choice=sum(a["selection"] != b["selection"] for a, b in complete),
        changed_cutoff=sum(
            a["measurements"]["cutoff_s"] != b["measurements"]["cutoff_s"] for a, b in complete
        ),
        earlier=sum(a["measurements"]["cutoff_s"] > b["measurements"]["cutoff_s"] for a, b in complete),
        nearest=describe([l for l, _ in complete]),
        ordered=describe([r for _, r in complete]),
    )


def report(name, record):
    pairs = recovery_summary.checked_pairs(ranking, name, record)
    contrast = recovery_summary.contrast(pairs, "shared", "learned")
    by_step = rollout_summary.match(pairs, "shared", "learned")
    return dict(
        runs=len(record["results"]),
        comparison=contrast,
        steps={step: detail(rows) for step, rows in by_step.items()},
    )


def read_record(name, base=recovery_summary.DATA):
    return recovery_summary.read_record(name, base, tag=TAG, schema=SCHEMA)


if __name__ == "__main__":
    sampling_summary.aggregate(__doc__, ranking, SCHEMA, TAG, report)
