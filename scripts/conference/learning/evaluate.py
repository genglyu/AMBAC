"""Freeze each practice bank, then compare four branches on paired, never-admitted tasks."""

import argparse
from pathlib import Path

from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.learning.bank import Bank
from ambac.twin.control.learning.short import FeedbackPrior
from scripts.conference.learning import runner, tasks
from scripts.conference.rollouts import guide

METHODS = dict(
    local=("nominal", "six", "local", "transfer"),
    large=("closest", "clock", "recall", "transfer"),
)
PAIRED = ("survey_sha", "estimate_sha", "excitation_sha", "response_sha")


def same_input(rows):
    for key in PAIRED:
        if len({r[key] for r in rows if r["outcome"] != "unknown"}) > 1:
            raise ValueError(f"Different observations before intervention: {key}")


def source(root, bank, pilot):
    tag = "pilot" if pilot else "evaluation"
    f = root / f"{tag}-{bank.scope}-inputs.json"
    record = dict(
        model=bank.export()["identity"],
        inputs=digest(runner.inputs()),
        branches=list(METHODS[bank.scope]),
        script=file_digest(Path(__file__)),
    )
    if f.exists() and runner.read(f) != record:
        raise ValueError("Changed evaluation source")
    return f, record


def prepare(bank, case, mode, prior):
    if bank.scope == "large" and mode != "closest":
        # Even for clock-only comparisons the same pre-declared book is read.
        return bank.guide(case["request"], book=guide("shared"), rule=mode)
    if bank.scope == "local" and mode == "transfer":
        return prior
    return runner.baseline(bank.scope, mode)


def evaluate(root, scope, part=(0, 1), limit=None):
    tag = "pilot" if limit else "memory"
    bank = Bank.read(runner.read(root / f"{tag}-{scope}.json"))
    if bank.scope != scope:
        raise ValueError("Different practice group")
    expected = tasks.LONG if scope == "large" else tasks.SHORT
    if not limit and len(bank.history) != expected:
        raise ValueError("Incomplete practice")
    if runner.read(root / "inputs.json") != runner.inputs():
        raise ValueError("Changed physics or receiver")
    f, record = source(root, bank, limit)
    offset, stride = part
    if not 0 <= offset < stride:
        raise ValueError("Bad worker")
    if offset == 0:
        runner.save(f, record)
    prior = FeedbackPrior.build(bank.entries) if scope == "local" else None
    target = root / "sample" if limit else root
    for (suite, group, i), case in tasks.design().items():
        if suite == "drill" or scope != group or i % stride != offset or (limit and i >= limit):
            continue
        methods = tasks.order(i, METHODS[scope])
        advisers = {m: prepare(bank, case, m, prior) for m in methods}
        for step in (5000, 2500):
            rows = [runner.trial_at(target, case, step, m, advisers[m]) for m in methods]
            same_input(rows)
            print(suite, group, i, step, *(f"{r['mode']}={r['outcome']}" for r in rows), flush=True)
    if source(root, bank, limit)[1] != record:
        raise ValueError("Mutation during evaluation")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("scope", choices=tuple(METHODS))
    p.add_argument("--part", nargs=2, metavar=("INDEX", "COUNT"), type=int, default=(0, 1))
    p.add_argument("--limit", type=int)
    args = p.parse_args()
    evaluate(args.root, args.scope, args.part, args.limit)
