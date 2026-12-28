"""Generate deterministic local teacher data. No visual assets are used."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from time import perf_counter

import numpy as np
from scipy.stats import qmc

from .effort import Vehicle
from .strategy import DIR, RIGS, SEED, STYLES, course, enumerate_styles, targets


def one(job):
    g, i, x = job
    rig = Vehicle(*RIGS[g // 2])
    c = course(g, x)
    try:
        a, b = enumerate_styles(rig, c)
    except Exception as e:
        raise RuntimeError(f"group={g}, sample={i}, route={c}") from e
    return g, i, targets(a, b), b


def dataset(power=7, valid=16, test=32, workers=14):
    DIR.mkdir(exist_ok=True, parents=True)
    n = 2**power + valid + test
    groups = len(RIGS) * 2
    # Same geometries across hardware, disjoint designs across splits.
    X = qmc.Sobol(d=3, scramble=True, seed=SEED).random_base2(int(np.ceil(np.log2(n))))[:n] * 2 - 1
    split = np.repeat([0, 1, 2], [2**power, valid, test])
    jobs = [(g, i, x) for i, x in enumerate(X) for g in range(groups)]
    start = perf_counter()
    with ProcessPoolExecutor(workers) as pool:
        for j, (g, i, y, m) in enumerate(pool.map(one, jobs)):
            if not j:
                Y = np.zeros((groups, n, *y.shape))
                metrics = np.zeros((groups, n, *m.shape))
            Y[g, i] = y
            metrics[g, i] = m
            if (j + 1) % 48 == 0 or j + 1 == len(jobs):
                print(
                    f"{j + 1}/{len(jobs)} cases, {(j + 1) * len(STYLES)} solves, {perf_counter() - start:.1f}s",
                    flush=True,
                )
                np.savez(DIR / ".partial.npz", X=X, Y=Y, metrics=metrics, split=split)
    (DIR / ".partial.npz").replace(DIR / "teacher.npz")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=14)
    parser.add_argument("--power", type=int, default=7)
    args = parser.parse_args()
    dataset(power=args.power, workers=args.workers)
