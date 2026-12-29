"""Check clearances within an adaptive feedback interval.

The original cargo group contains a known counterexample. A separate panel
pairs alternative guards on independently drawn loaded single-arm models.
Half the new directions are uniform on the sphere, half sample around the old
axis where the failure occurred. Methods use identical initial measurements.
"""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import lru_cache, partial
from pathlib import Path

import numpy as np

from ambac.twin.authority import DIRECTIONS
from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.ms_trim import FLIGHT
from scripts.conference import optical, recovery
from scripts.conference.media import read

SEED = 20280412
ORDER_SEED = 20280413
SUITES = ("cargo", "loaded", "transfer")


def tasks(suite):
    if suite == "cargo":
        for task in optical.tasks("cargo"):
            if task["mode"] == "anticipate":
                yield task | dict(mode="interior")
        return
    if suite == "transfer":
        for task in recovery.tasks("general"):
            if task["mode"] == "neighbours":
                yield task | dict(mode="checked", suite=suite)
        return
    if suite != "loaded":
        raise ValueError("Invalid sampling experiment")
    rng = np.random.default_rng(SEED)
    perm = np.random.default_rng(ORDER_SEED)
    noise = read(optical.NOISE)
    for i in range(240):
        key = ("ball", "zeong", "oggo")[i // 80]
        axis = rng.normal(size=3)
        group = "sphere" if i % 2 else "near"
        if group == "near":
            u = DIRECTIONS[8]
            axis -= u * (u @ axis)
            delta = np.deg2rad(rng.uniform(0.0, 2.5))
            axis = np.cos(delta) * u + np.sin(delta) * axis / np.linalg.norm(axis)
        request = dict(
            state=dict(vehicle=key + FLIGHT[key][0]),
            goal=dict(relative_rotvec_deg=(30 * axis / np.linalg.norm(axis)).tolist()),
        )
        seed = int(rng.integers(2**30))
        scene = dict(
            limbs=dict(left_arm="missing"),
            attachment=dict(kind="rigid", mass_kg=float(rng.uniform(200, 2800))),
        )
        for step in (5000, 2500):
            for mode in perm.permutation(["neighbours", "checked"]).tolist():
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


@lru_cache(maxsize=3)
def guide(mode):
    if mode == "interior":
        return replace(optical.guide("anticipate"), interleave=True)
    if mode == "checked":
        return replace(recovery.guide("neighbours"), interleave=True)
    if mode == "neighbours":
        return recovery.guide("neighbours")
    raise ValueError("Unknown sampling mode")


def context(suite, peers):
    base = recovery.context("general" if suite == "transfer" else "retry", peers)
    base["inputs"][Path(__file__).name] = file_digest(Path(__file__))
    if suite == "loaded":
        base.update(seed=SEED, method_order=ORDER_SEED)
    if suite == "cargo":
        base.update(seed=optical.SEED)
    return base | dict(suite=suite)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("destination", type=Path)
    p.add_argument("--suite", choices=SUITES, required=True)
    p.add_argument("--peer", type=Path, action="append", default=[])
    p.add_argument("--workers", type=int, default=1)
    args = p.parse_args()
    root = args.destination / args.suite
    root.mkdir(exist_ok=True, parents=True)
    header = context(args.suite, [file_digest(p) for p in args.peer])
    jobs = [(root, args.peer, digest(header), t) for t in tasks(args.suite)]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(partial(recovery.evaluate, adviser=guide), jobs))
    print(Counter((r["mode"], r["outcome"]) for r in rows))
    write(root / "study.json", dict(**header, results=rows))


if __name__ == "__main__":
    main()
