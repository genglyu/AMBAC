"""Expanded retrieval on one diagnostic and one newly sampled single-arm panel.

The first panel repeats every physical case including baseline successes. The
second randomizes method order within each scene/step and recreates both arms
of the comparison from the same public request, sensor noise and private plant.
"""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path
from time import perf_counter

import mujoco as mj
import numpy as np

from ambac.twin.build import write
from ambac.twin.control.adaptive.execution import adapt
from ambac.twin.control.adaptive.neighbour import SearchBook
from ambac.twin.control.gate import ControlError, digest, file_digest, record_rejection, replay
from ambac.twin.ms_trim import FLIGHT
from scripts.conference import optical
from scripts.conference.media import ROOT, read
from scripts.study.adaptive_reconstruction import audit

SEED = 20280403
ORDER_SEED = 20280404
SUITES = ("retry", "general")


def tasks(suite):
    if suite == "retry":
        for task in optical.tasks("fresh"):
            if task["mode"] == "anticipate":
                yield task | dict(mode="neighbours", suite=suite)
        return
    if suite != "general":
        raise ValueError("Unregistered retrieval experiment")
    rng = np.random.default_rng(SEED)
    perm = np.random.default_rng(ORDER_SEED)
    noise = read(optical.NOISE)
    for i in range(240):
        key = ("ball", "zeong", "oggo")[i // 80]
        family = "left_arm" if i % 80 < 32 else "right_arm" if i % 80 < 64 else "loaded"
        u = rng.normal(size=3)
        request = dict(
            state=dict(vehicle=key + FLIGHT[key][0]),
            goal=dict(relative_rotvec_deg=(30 * u / np.linalg.norm(u)).tolist()),
        )
        if family == "loaded":
            scene = dict(
                limbs={"left_arm": "missing"},
                attachment=dict(kind="rigid", mass_kg=float(rng.uniform(200, 2800))),
            )
        else:
            scene = dict(
                limbs={family: "missing"},
                loss=dict(body="hull", fraction=float(rng.uniform(0.04, 0.19))),
            )
        seed = int(rng.integers(2**30))
        for step in (5000, 2500):
            for mode in perm.permutation(["anticipate", "neighbours"]).tolist():
                yield dict(
                    suite=suite,
                    case=i,
                    vehicle=key,
                    group=family,
                    request=request,
                    scene=scene,
                    mode=mode,
                    step_us=step,
                    seed=seed,
                    noise=noise,
                )


def context(suite, peers):
    paths = [ROOT / "ambac/twin/control/adaptive" / (s + ".py") for s in (*optical.SOURCES, "neighbour")]
    paths.extend([Path(__file__), Path(optical.__file__), optical.BOOK, optical.STROKES, optical.NOISE])
    return dict(
        suite=suite,
        seed=SEED if suite == "general" else optical.FRESH["fresh"],
        method_order=ORDER_SEED if suite == "general" else None,
        engine=mj.__version__,
        numpy=np.__version__,
        inputs={p.name: file_digest(p) for p in paths},
        peers=peers,
    )


@lru_cache(maxsize=2)
def guide(mode):
    if mode == "neighbours":
        return SearchBook.read(optical.BOOK, strokes=optical.STROKES, anticipate=True)
    if mode == "anticipate":
        return optical.guide(mode)
    raise ValueError("Invalid method")


def evaluate(parameters, *, adviser=None):
    root, peers, inputs, task = parameters
    folder = root / "{case:03d}-{step_us}-{mode}".format(**task)
    result = folder / "readings.json"
    label = task | dict(inputs=inputs)
    if result.exists():
        saved = read(result)
        if any(saved[k] != v for k, v in label.items()):
            raise ValueError("Unmatched episode")
        return saved
    book = guide(task["mode"]) if adviser is None else adviser(task["mode"])
    tic = perf_counter()
    try:
        trial = adapt(
            task["request"],
            task["scene"],
            adviser=book,
            seed=task["seed"],
            noise=task["noise"],
            step=task["step_us"] * 1e-6,
        )
    except ControlError as exc:
        if not hasattr(exc, "execution"):
            raise
        path = record_rejection(folder, exc, task["request"])
        proof = exc.execution.summary
        if proof["outcome"] != "unknown":
            raise ValueError("Result without admissible execution") from exc
        extra = dict(within_18s=False, rejections=optical.describe(exc), reason=str(exc))
    else:
        elapsed = perf_counter() - tic
        trial.save(folder)
        path = folder
        proof = trial.report["weftlark"]
        extra = optical.complete(trial) | dict(lookups=trial.report["adviser"].get("lookups", []))
        if "ranking" in trial.report["adviser"]:
            extra["ranking"] = trial.report["adviser"]["ranking"]
        if "reused" in trial.plan:
            extra.update(unique_shapes=trial.plan["unique_shapes"], reused=trial.plan["reused"])
    if proof["outcome"] == "unknown":
        elapsed = perf_counter() - tic
    if proof["writes"] != proof["acknowledgements"] or proof["physical_outcome"] != "unknown":
        raise ValueError("Unexpected command receipts")
    for peer in peers:
        if replay(path, peer) != proof:
            raise ValueError("Protocol mismatch")
    log = file_digest(path / "weftlark.jsonl.gz")
    status = dict(method=task["mode"], run=proof["run"], outcome=proof["outcome"], evidence=log)
    checked = audit((folder, status), memory=None, adviser=book)
    if checked["reconstructed"] != (proof["outcome"] != "unknown"):
        raise ValueError("Reconstruction missing")
    saved = (
        label
        | extra
        | dict(
            events=proof["events"],
            writes=proof["writes"],
            outcome=proof["outcome"],
            wall_s=elapsed,
            log=log,
            run=proof["run"],
            rebuilt=checked.get("derived_sha256"),
            channels=checked.get("raw_sha256"),
        )
    )
    write(result, saved)
    print(folder.name, task["vehicle"], saved["outcome"], len(extra.get("lookups", [])), flush=True)
    return saved


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("destination", type=Path)
    p.add_argument("--suite", choices=SUITES, required=True)
    p.add_argument("--peer", type=Path, action="append", default=[])
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--limit", type=int)
    args = p.parse_args()
    root = args.destination / args.suite
    root.mkdir(exist_ok=True, parents=True)
    header = context(args.suite, [file_digest(p) for p in args.peer])
    jobs = [(root, args.peer, digest(header), t) for t in tasks(args.suite)][: args.limit]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(evaluate, jobs))
    print(Counter((r["mode"], r["outcome"]) for r in rows))
    write(root / ("sample.json" if args.limit else "study.json"), dict(**header, results=rows))


if __name__ == "__main__":
    main()
