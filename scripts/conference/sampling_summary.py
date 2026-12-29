"""Reconstruct paired interior-interval vetoes and separate the previous diagnostic."""

import argparse
from collections import Counter
from pathlib import Path

from scripts.conference import optical_summary, recovery, recovery_summary, sampling

SCHEMA = "ambac.sampling/1"
TAG = "sampling"


def report(name, record):
    pairs = recovery_summary.checked_pairs(sampling, name, record)
    if name == "cargo":
        earlier = optical_summary.read_record(name)
        original = optical_summary.cases(name, earlier)
        left, right = "anticipate", "interior"
    else:
        left, right = "neighbours", "checked"
        if name == "transfer":
            earlier = recovery_summary.read_record("general")
            original = recovery_summary.checked_pairs(recovery, "general", earlier)
    if name != "loaded":
        if earlier["peers"] != record["peers"]:
            raise ValueError("Unmatched receivers")
        pairs.extend(p for p in original if p[0]["mode"] == left)
    comparison = recovery_summary.contrast(pairs, left, right)
    selected = [pair for pair in pairs if pair[0]["mode"] == right]
    for pair in selected:
        for r in pair:
            for p in r.get("previews", []):
                if p["applied"] and (p.get("interior_gap_m", -1) < 0.008 or p["sampled_gap_m"] < 0.008):
                    raise ValueError("Missing or failed interior check")
                if p.get("kept") == "interior_clearance" and (
                    p["interior_gap_m"] >= 0.008 or p["interior_at_s"] is None
                ):
                    raise ValueError("Missing veto witness")
    alerts = [
        (b["case"], p)
        for a, b in selected
        for p in b.get("previews", [])
        if p.get("kept") == "interior_clearance"
    ]
    fine = [p for a, b in selected for p in b.get("previews", [])]
    return dict(
        runs=len(record["results"]),
        comparison=comparison,
        fine=dict(
            rejections=len(alerts),
            cases=sorted(set(i for i, _ in alerts)),
            applied=sum(p["applied"] for p in fine),
            decisions=dict(Counter(p.get("kept", "applied") for p in fine)),
            milliseconds=optical_summary.distribution(p["wall_ms"] for p in fine),
            exceeded_40ms=sum(p["wall_ms"] > 40 for p in fine),
        ),
    )


def read_record(name, base=recovery_summary.DATA):
    return recovery_summary.read_record(name, base, tag=TAG, schema=SCHEMA)


def aggregate(doc, study, schema, tag, evaluate):
    p = argparse.ArgumentParser(description=doc)
    p.add_argument("root", type=Path)
    p.add_argument("--output", type=Path, default=recovery_summary.DATA)
    args = p.parse_args()
    recovery_summary.archive(
        args.root, args.output, study=study, tag=tag, evaluate=evaluate, schema=schema
    )


if __name__ == "__main__":
    aggregate(__doc__, sampling, SCHEMA, TAG, report)
