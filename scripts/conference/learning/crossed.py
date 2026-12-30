"""Replicate short-action learning in a fully crossed contact experiment.

The original task generator correlated zero damping, the type of contact and
arm loss. Here every one of the 24 cells gets independent fresh tasks.
"""

import argparse
from functools import lru_cache
from itertools import product
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.learning.short import FeedbackPrior
from ambac.twin.control.retained import load_bank
from scripts.conference.learning import evaluate, runner, screen, tasks
from scripts.study.adaptive_control import example

SEED = 20310406
ORDER = 20310407
REPEAT = 10
MODES = ("six", "local", "transfer")
CELLS = tuple(product(("push", "cable"), (False, True), (False, True), (0, 1, 10)))


def stratum(task):
    return (
        task["family"],
        "limbs" in task["scene"],
        "damping_Ns_m" in task["scene"]["attachment"],
        round(task["noise"].get("angle_rad", 0) * 1e6),
    )


@lru_cache(maxsize=1)
def design():
    rng = np.random.default_rng(SEED)
    goals = {digest(t["request"]["goal"]) for t in tasks.design().values()}
    items = []
    for _ in range(REPEAT):
        for cell_id in rng.permutation(len(CELLS)):
            contact, absent, damped, multiplier = cell = CELLS[cell_id]
            r = example(rng, contact, int(not absent), False)
            body = r["scene"]["attachment"]
            if damped:
                body["damping_Ns_m"] = float(rng.uniform(240, 2150))
            u = rng.normal(size=3)
            turn = u / np.linalg.norm(u) * rng.uniform(1, 7.42)
            r["job"]["goal"] = dict(
                relative_rotvec_deg=turn.tolist(), force_N=float(rng.uniform(1050, 2450))
            )
            goal = digest(r["job"]["goal"])
            noise = (
                dict(
                    angle_rad=1e-6 * multiplier,
                    position_m=1e-5 * multiplier,
                    accel_m_s2=2e-5 * multiplier,
                )
                if multiplier
                else {}
            )
            item = dict(
                scope="local",
                suite="crossed",
                family=contact,
                index=len(items),
                seed=r["seed"],
                request=r["job"],
                scene=r["scene"],
                noise=noise,
            )
            if stratum(item) != cell or goal in goals:
                raise ValueError("Mismatched cell or repeated task")
            goals.add(goal)
            items.append(item)
    return tuple(items)


def schedule(item):
    return np.random.default_rng(ORDER + item["index"]).permutation(MODES).tolist()


def plan(bank):
    return dict(
        seed=SEED,
        order=ORDER,
        schemes=list(MODES),
        cases=len(design()),
        primary="paired difference of executed cost on shared dual successes, transfer minus local",
        secondary=[
            "success, failure and unknown counts",
            "agreement with the best passing six-way forecast",
            "travel, work and peak torque ratio on paired successes",
        ],
        strata="push/tow, arm state, damping and noise",
        tasks=digest(design()),
        sequence=digest([schedule(t) for t in design()]),
        practice=bank.export()["identity"],
        inputs=runner.inputs(),
        design=file_digest(Path(__file__)),
        pairing=file_digest(Path(evaluate.__file__)),
        steps=list(screen.PHYSICS),
    )


def run(root, part, register):
    bank = load_bank("local")
    expected = plan(bank)
    dest = root / "crossed-plan.json"
    if register and not dest.exists():
        runner.save(dest, expected)
    if runner.read(dest) != expected:
        raise ValueError("Changed design")
    if register:
        print(dest, digest(expected), expected["cases"])
        return
    offset, stride = part
    if not 0 <= offset < stride:
        raise ValueError("Invalid worker")
    prior = FeedbackPrior.build(bank.entries)
    for task in design():
        if task["index"] % stride != offset:
            continue
        methods = {m: evaluate.prepare(bank, task, m, prior) for m in schedule(task)}
        for step in screen.PHYSICS:
            rows = [runner.trial_at(root, task, step, m, a) for m, a in methods.items()]
            evaluate.same_input(rows)
            print(task["index"], step, *(r["outcome"] for r in rows), flush=True)
    if plan(bank) != expected:
        raise ValueError("Updated after registration")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--register", action="store_true")
    p.add_argument("--part", nargs=2, type=int, default=(0, 1))
    args = p.parse_args()
    run(args.root, args.part, args.register)
