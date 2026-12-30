"""Frozen validation follow-up with unseen tasks, three orderings and identical budgets."""

from dataclasses import replace
from functools import lru_cache
from pathlib import Path

from ambac.twin.control.adaptive.ranker import Ranker
from ambac.twin.control.gate import file_digest
from scripts.conference import ranking, rollouts, train_ranker

SEED = 20280714
ORDER_SEED = 20280715
COUNT = 600
MODES = ("shared", "learned", "due")
SUITES = ("timing",)


def tasks(suite):
    if suite not in SUITES:
        raise ValueError("Invalid timed population")
    yield from ranking.population(suite, SEED, ORDER_SEED, COUNT, MODES)


@lru_cache(maxsize=3)
def guide(mode):
    if mode != "due":
        return ranking.guide(mode)
    book = ranking.guide("shared")
    strategy = Ranker.read(train_ranker.DUE, book.practice)
    if not strategy.deadline:
        raise ValueError("The conditional deadline head is required")
    return replace(book, ranker=strategy)


def context(suite, peers):
    header = ranking.context("order", peers)
    for p in (Path(__file__), Path(train_ranker.__file__), train_ranker.DUE):
        header["inputs"][p.name] = file_digest(p)
    return header | dict(suite=suite, seed=SEED, method_order=ORDER_SEED, count=COUNT, modes=list(MODES))


def main():
    args = rollouts.arguments(__doc__, SUITES)
    header = context(args.suite, [file_digest(p) for p in args.peer])
    rollouts.pair(args, header, tasks, guide, variants=len(MODES))


if __name__ == "__main__":
    main()
