"""Generate independent nonlinear inverse-kinematics labels for the open stroke."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from time import perf_counter

import numpy as np
from scipy.stats import qmc

from .effort import Vehicle
from .slew import DIR, SCALE, Inverse
from .strategy import SEED


@lru_cache(maxsize=1)
def solver():
    return Inverse(Vehicle("rx78"), learned=False)


def label(x):
    inv = solver()
    v = x * SCALE
    u, n = inv.optimize(v)
    y, info = inv.correct(v, u)
    return y - inv.K @ v, n, info["evaluations"]


def points(n):
    u = qmc.Sobol(3, seed=SEED + 1).random_base2(int(np.ceil(np.log2(n))))[:n].T
    z = 2 * u[0] - 1
    r = np.sqrt(1 - z * z)
    a = u[1] * np.pi * 2
    return np.stack([r * np.cos(a), r * np.sin(a), z], axis=1) * np.cbrt(u[2, None]).T


def teach(workers=14, count=8192, valid=512, test=256):
    start = perf_counter()
    X = points(count + valid + test)
    split = np.repeat([0, 1, 2], [count, valid, test])
    y = []
    nit = []
    checks = []
    with ProcessPoolExecutor(workers) as pool:
        for i, (d, n, e) in enumerate(pool.map(label, X, chunksize=8)):
            y.append(d)
            nit.append(n)
            checks.append(e)
            if (i + 1) % 1024 == 0:
                print(f"{i + 1}/{len(X)} labels in {perf_counter() - start:.2f}s", flush=True)
    DIR.mkdir(exist_ok=True, parents=True)
    np.savez(DIR / "slew_teacher.npz", X=X, Y=np.array(y)[None], split=split, nit=nit, checks=checks)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=14)
    args = ap.parse_args()
    teach(args.workers)
