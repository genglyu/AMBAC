"""Same target, same initial observations, same budget, avoid repeated solves.

Take 30 tasks per machine in fixed strata. Compare two implementations from
scratch, randomizing the order of paired runs and fixing all non-time inputs.
"""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache, partial
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.adaptive.neighbour import SinglePassBook
from ambac.twin.control.gate import digest, file_digest
from scripts.conference import optical, recovery, sampling

SEED = 20280502
ORDER_SEED = 20280503
SUITES = ("reuse",)


def tasks(suite):
    if suite != "reuse":
        raise ValueError("Invalid test set")
    rng = np.random.default_rng(SEED)
    order = np.random.default_rng(ORDER_SEED)
    samples = set()
    for start in (0, 80, 160):
        for a, b, n in ((0, 32, 12), (32, 64, 12), (64, 80, 6)):
            samples.update(rng.choice(np.arange(start + a, start + b), size=n, replace=False))
    for task in recovery.tasks("general"):
        if task["case"] in samples and task["mode"] == "neighbours":
            for mode in order.permutation(["checked", "shared"]).tolist():
                yield task | dict(mode=mode, suite=suite)


@lru_cache(maxsize=2)
def guide(mode):
    if mode == "checked":
        return sampling.guide(mode)
    if mode == "shared":
        return SinglePassBook.read(
            optical.BOOK, strokes=optical.STROKES, anticipate=True, interleave=True
        )
    raise ValueError("Unknown review mode")


def context(suite, peers):
    header = sampling.context("transfer", peers)
    header["inputs"][Path(__file__).name] = file_digest(Path(__file__))
    return header | dict(suite=suite, selection=SEED, method_order=ORDER_SEED)


def pair(args, header, make_tasks, adviser, *, variants=2):
    path = args.destination / args.suite
    path.mkdir(exist_ok=True, parents=True)
    jobs = [(path, args.peer, digest(header), t) for t in make_tasks(args.suite)]
    if len(jobs) % variants:
        raise ValueError("Unpaired trial")
    with ProcessPoolExecutor(args.workers) as pool:
        # Keep the variants of the same task on one worker, back to back.
        rows = list(pool.map(partial(recovery.evaluate, adviser=adviser), jobs, chunksize=variants))
    print(Counter((r["mode"], r["outcome"]) for r in rows))
    write(path / "study.json", dict(**header, results=rows))


def arguments(description, suites):
    p = argparse.ArgumentParser(description=description)
    p.add_argument("destination", type=Path)
    p.add_argument("--suite", choices=suites, required=True)
    p.add_argument("--peer", type=Path, action="append", default=[])
    p.add_argument("--workers", type=int, default=1)
    return p.parse_args()


def main():
    args = arguments(__doc__, SUITES)
    pair(args, context(args.suite, [file_digest(p) for p in args.peer]), tasks, guide)


if __name__ == "__main__":
    main()
