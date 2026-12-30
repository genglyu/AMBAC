"""Fresh paired comparison after a transferred path nearly doubled one movement.

The nearest-five order and the two clock slots per direction are fixed before
comparing a public seed, direct substitution, and correction-time screening.
"""

import argparse
from functools import lru_cache
from pathlib import Path

import numpy as np

from ambac.twin.control import screened
from ambac.twin.control.adaptive.ranker import VEHICLES
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.retained import load_bank, repertoire
from scripts.conference.learning import evaluate, runner, tasks
from scripts.conference.media import read
from scripts.conference.optical import NOISE

SEEDS = {"offset": 20310302, "uniform": 20310303}
ORDER = 20310304
REPETITIONS = 10
PHYSICS = (5000, 2500)


@lru_cache(maxsize=1)
def design():
    archived = tasks.design()
    goals = {digest(c["request"]["goal"]) for c in archived.values()}
    cases = []
    families = ("left_arm", "right_arm", "loaded")
    for suite, seed in SEEDS.items():
        rng = np.random.default_rng(seed)
        for i in range(REPETITIONS * 18):
            # Cross each family with each hull and amplitude interval.
            name = VEHICLES[i % 3]
            family = families[(i // 3) % 3]
            side = "right_arm" if family == "right_arm" else "left_arm"
            if suite == "offset":
                anchor = int(rng.integers(0, 26)) * 6 + (3 if side == "right_arm" else 0) + i % 3
                trial = archived["drill", "large", anchor]
                centre = np.asarray(trial["request"]["goal"]["relative_rotvec_deg"])
                axis = tasks.vector(centre / np.linalg.norm(centre), rng, rng.uniform(6, 16))
            else:
                axis = rng.normal(size=3)
                axis /= np.linalg.norm(axis)
            angle = rng.uniform(22, 28) if i // 9 % 2 == 0 else rng.uniform(32, 38)
            goal = dict(relative_rotvec_deg=(axis * angle).tolist())
            if digest(goal) in goals:
                raise ValueError("Unexpected repeated command")
            goals.add(digest(goal))
            scene = dict(limbs={side: "missing"})
            if family == "loaded":
                scene["attachment"] = dict(kind="rigid", mass_kg=float(rng.uniform(200, 2800)))
            else:
                scene["loss"] = dict(body="hull", fraction=float(rng.uniform(0.04, 0.19)))
            cases.append(
                dict(
                    index=i,
                    suite=suite,
                    scope="large",
                    request=dict(state=dict(vehicle=name), goal=goal),
                    family=family,
                    scene=scene,
                    seed=int(rng.integers(1, 2**30)),
                    noise=read(NOISE),
                )
            )
    return tuple(cases)


def schedule(case):
    seed = ORDER + case["index"] + 10000 * list(SEEDS).index(case["suite"])
    return np.random.default_rng(seed).permutation(screened.MODES).tolist()


def plan(bank):
    return dict(
        seeds=SEEDS,
        order=ORDER,
        schemes=list(screened.MODES),
        executions_per_request=len(screened.MODES) * len(PHYSICS),
        primary="18 s dual-step pass rate in 360 tasks, screen minus catalogue",
        secondary=[
            "screen minus substitution",
            "dual-step coverage",
            "paired cutoff and work on shared successes",
            "wall time, seed corrections and lookups on completed decisions",
        ],
        cases=len(design()),
        tasks=digest(design()),
        sequence=digest([schedule(c) for c in design()]),
        practice=bank.export()["identity"],
        algorithm=file_digest(Path(screened.__file__)),
        runner=file_digest(Path(__file__)),
        pairing=file_digest(Path(evaluate.__file__)),
        inputs=runner.inputs(),
    )


def run(root, part, register=False):
    bank = load_bank("large")
    expected = plan(bank)
    dest = root / "screen-plan.json"
    if register and not dest.exists():
        runner.save(dest, expected)
    if runner.read(dest) != expected:
        raise ValueError("Plan or model changed")
    if register:
        print(dest, digest(expected), expected["cases"], flush=True)
        return
    offset, stride = part
    if not 0 <= offset < stride:
        raise ValueError("Invalid worker")
    # Alternate the two strata to distribute the host workload.
    for case in sorted(design(), key=lambda t: t["index"]):
        if case["index"] % stride != offset:
            continue
        variants = {
            m: screened.prepare(repertoire(), bank, case["request"], variant=m) for m in schedule(case)
        }
        for step in PHYSICS:
            rows = [runner.trial_at(root, case, step, m, p) for m, p in variants.items()]
            evaluate.same_input(rows)
            print(case["suite"], case["index"], step, *[r["outcome"] for r in rows], flush=True)
    if plan(bank) != expected:
        raise ValueError("Changed screening run")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--register", action="store_true")
    p.add_argument("--part", nargs=2, type=int, default=(0, 1))
    a = p.parse_args()
    run(a.root, a.part, register=a.register)
