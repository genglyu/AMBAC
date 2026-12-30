"""Closed-loop comparison of frozen ordering and nearest-axis ordering."""

from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import numpy as np

from ambac.twin.control.adaptive import ranker
from ambac.twin.control.gate import file_digest
from ambac.twin.ms_trim import FLIGHT
from scripts.conference import optical, rollouts, train_ranker
from scripts.conference.media import read

SEED = 20280619
ORDER_SEED = 20280620
SUITES = ("order",)


def tasks(suite):
    if suite != "order":
        raise ValueError("Unknown ordering study")
    yield from population(suite, SEED, ORDER_SEED, 240, ("shared", "learned"))


def population(suite, seed, order_seed, count, modes):
    rng = np.random.default_rng(seed)
    perm = np.random.default_rng(order_seed)
    noise = read(optical.NOISE)
    for i in range(count):
        key = ("ball", "zeong", "oggo")[i % 3]
        group = ("left_arm", "right_arm", "left_arm", "right_arm", "loaded")[(i // 3) % 5]
        u = rng.normal(size=3)
        request = dict(
            state=dict(vehicle=key + FLIGHT[key][0]),
            goal=dict(relative_rotvec_deg=(30 * u / np.linalg.norm(u)).tolist()),
        )
        if group == "loaded":
            scene = dict(
                limbs={"left_arm": "missing"},
                attachment=dict(kind="rigid", mass_kg=float(rng.uniform(200, 2800))),
            )
        else:
            scene = dict(
                limbs={group: "missing"}, loss=dict(body="hull", fraction=float(rng.uniform(0.04, 0.19)))
            )
        seed = int(rng.integers(2**30))
        for step in (5000, 2500):
            for mode in perm.permutation(modes).tolist():
                yield dict(
                    suite=suite,
                    case=i,
                    vehicle=key,
                    group=group,
                    request=request,
                    scene=scene,
                    mode=mode,
                    step_us=step,
                    seed=seed,
                    noise=noise,
                )


@lru_cache(maxsize=2)
def guide(mode):
    book = rollouts.guide("shared")
    if mode == "shared":
        return book
    if mode == "learned":
        return replace(book, ranker=ranker.Ranker.read(train_ranker.MODEL, book.practice))
    raise ValueError("Unknown search strategy")


def context(suite, peers):
    header = rollouts.context("reuse", peers)
    del header["selection"]
    for p in (Path(__file__), Path(ranker.__file__), train_ranker.MODEL):
        header["inputs"][p.name] = file_digest(p)
    return header | dict(suite=suite, seed=SEED, method_order=ORDER_SEED)


def main():
    args = rollouts.arguments(__doc__, SUITES)
    rollouts.pair(args, context(args.suite, [file_digest(p) for p in args.peer]), tasks, guide)


if __name__ == "__main__":
    main()
