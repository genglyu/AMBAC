"""Fixed experiment design. Private scenes only enter the simulator and scorer."""

from functools import lru_cache

import numpy as np

from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.adaptive.ranker import VEHICLES
from ambac.twin.control.gate import digest
from scripts.conference.media import read
from scripts.conference.optical import NOISE
from scripts.study.adaptive_teacher import tasks as local_tasks

# Never reuse training, calibration or publication evaluation streams.
SEEDS = dict(drill=(20310216, 20310217), nearby=(20310220, 20310221), sphere=(20310222, 20310223))
ORDER_SEED = 20310224
SHORT = 240
LONG = 156
TEST_SHORT = 400
TEST_LONG = 120


def vector(u, rng, angle):
    d = rng.normal(size=3)
    d -= u * (u @ d)
    r = np.deg2rad(angle)
    return u * np.cos(r) + d / np.linalg.norm(d) * np.sin(r)


def local(suite):
    count = SHORT if suite == "drill" else TEST_SHORT
    seed = SEEDS[suite][0]
    series = list(local_tasks(seed, count // 5))
    rng = np.random.default_rng(seed + 50000)
    for i, e in enumerate(series):
        job = e["job"]
        # Independent goals, including a number of formerly difficult off-axis pulls.
        u = rng.normal(size=3)
        turn = u / np.linalg.norm(u) * rng.uniform(1.0, 7.42)
        job["goal"]["relative_rotvec_deg"] = turn.tolist()
        if e["family"] in ("push", "cable"):
            job["goal"]["force_N"] = float(rng.uniform(1050, 2450))
            obj = e["scene"]["attachment"]
            # Do not reveal even the damping regime to the adviser.
            if i % 4:
                obj["damping_Ns_m"] = float(rng.uniform(240, 2150))
            else:
                obj.pop("damping_Ns_m", None)
        yield dict(
            index=i,
            scope="local",
            suite=suite,
            family=e["family"],
            request=job,
            seed=e["seed"],
            noise=e["noise"],
            scene=e["scene"],
        )


def large(suite):
    seed = SEEDS[suite][1]
    rng = np.random.default_rng(seed)
    count = LONG if suite == "drill" else TEST_LONG
    anchors = np.random.default_rng(SEEDS["drill"][1] + 8500)
    centres = [vector(DIRECTIONS[i // 6], anchors, anchors.uniform(2, 9)) for i in range(LONG)]
    # Use a different ordered subset of axes in each vehicle/side cell.
    chosen = np.array([rng.permutation(26) for _ in range(6)])
    for i in range(count):
        name = VEHICLES[i % 3]
        side = "left_arm" if (i // 3) % 2 == 0 else "right_arm"
        if suite == "drill":
            goal = centres[i] * 30.0
        else:
            if suite == "nearby":
                reference = centres[6 * int(chosen[i % 6, i // 6]) + i % 6]
                u = vector(reference, rng, rng.uniform(6, 16))
            else:
                u = rng.normal(size=3)
                u /= np.linalg.norm(u)
            # No 30-degree command in the evaluation; both smaller and larger turns.
            goal = u * (rng.uniform(22, 28) if (i // 6) % 2 == 0 else rng.uniform(32, 38))
        job = dict(state=dict(vehicle=name), goal=dict(relative_rotvec_deg=goal.tolist()))
        scene = dict(limbs={side: "missing"})
        carry = side == "left_arm" and (i // 6) % 3 == 0
        if carry:
            scene["attachment"] = dict(kind="rigid", mass_kg=float(rng.uniform(200, 2800)))
        else:
            scene["loss"] = dict(body="hull", fraction=float(rng.uniform(0.04, 0.19)))
        yield dict(
            index=i,
            scope="large",
            suite=suite,
            family="loaded" if carry else side,
            request=job,
            scene=scene,
            seed=int(rng.integers(1, 2**30)),
            noise=read(NOISE),
        )


@lru_cache(maxsize=1)
def design():
    items = {}
    command = set()
    for suite in SEEDS:
        for group in (large,) if suite == "nearby" else (local, large):
            for item in group(suite):
                k = suite, item["scope"], item["index"]
                tag = digest(item["request"]["goal"])
                if k in items or tag in command:
                    raise ValueError("Repeated case or goal")
                command.add(tag)
                items[k] = item
    return items


def order(index, methods):
    return np.random.default_rng(ORDER_SEED + index).permutation(methods).tolist()
