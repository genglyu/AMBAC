"""Build a library of floating-base turns between three thrust pulses.

There is no state reset between pulses. An intermediate rotation only fixes
the thrust axis. Roll is carried through to the next optimization. The final
pose fixes all three axes, optionally requiring a return to the home shape.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .boost import get
from .origin_controls import DEST
from .origin_study import write_json
from .simulate import clearance
from .soles import HOME, Rig
from .spatial import ZERO, Arc, integrate, quaternion
from .steering import Geometric, aim, direction, shape, steering_pose
from .steering import Path as Turn

BASE = DEST / "course"
TRIMS = ("quick90", "near90", "full90")
PAIRS = [(a, a) for a in TRIMS] + [("quick90", "full90"), ("full90", "quick90")]
SEEDS = ((6, 0), (8, 1), (7, 2), (8, 3))
VELOCITIES = np.array([[5.0, 0.0, 0.0], [0.0, 4.0, 3.0], [0.0, 0.0, 0.0]])
FINAL = (17.0, -21.0, 33.0)


def attitude(goal=FINAL):
    return Rotation.from_euler("ZYX", goal, degrees=True)


def prepare(rig, name):
    q, u = get(name)
    keys = HOME + np.array([0.18, 0.82, 1.0])[:, None] * (q - HOME)
    a = Arc(rig.c, keys, 800, trajectory=shape(HOME, keys, 800))
    target = integrate(a.geometric)
    aim_error = np.linalg.norm(target.apply(steering_pose(rig, q, u)) - [1.0, 0.0, 0.0])
    if aim_error > 1e-7:
        raise ValueError(f"{name} does not accelerate forward: {aim_error:.3g}")
    x = np.tile(rig.m.qpos0, (len(a.q), 1))
    x[:, 7:] = a.q
    return Turn(
        HOME.tolist(),
        keys.tolist(),
        list(quaternion(target)),
        0.0,
        None,
        a.measures(ZERO),
        float(clearance(rig.m, x, 1)),
    )


def pointing(rig, previous, rotation, name, delta, n, seed, free_roll=True, first=False):
    q, u = get(name)
    axis = steering_pose(rig, q, u)
    target = aim(axis, rotation.inv().apply(direction(delta)))
    p = Geometric(
        rig.c,
        previous,
        target,
        finish=q,
        axis=axis if free_roll else None,
        controls=n,
        n=24 if first else 28,
    )
    return p.feasible(index=seed, iterations=68 if first else 72)


def finish(rig, prev, R, goal, n, seed, reset, reserve):
    p = Geometric(
        rig.c,
        prev,
        R.inv() * attitude(goal),
        finish=HOME if reset else None,
        reserve=reserve,
        controls=n,
        n=28,
    )
    return p.feasible(index=seed, iterations=70)


def orientation(turns):
    R = Rotation.identity()
    for p in turns:
        R = R * p.relative
    return R


def worker(job):
    stage, folder, t, settings = job
    name = "_".join(str(i) for i in t)
    file = folder / stage / (name + ".json")
    rig = Rig(90.0)
    velocity = np.asarray(settings["velocity"])
    try:
        if stage == "redirect":
            a, b, n, seed = t
            pre = prepare(rig, a)
            p = pointing(
                rig,
                pre.end,
                pre.relative,
                b,
                velocity[1] - velocity[0],
                n,
                seed,
                settings["free_roll"],
                True,
            )
            doc = dict(trim=[a, b], turns=[asdict(pre), asdict(p)])
        elif stage == "brake":
            before, c, n, seed = t
            doc = json.loads((folder / "redirect" / (before + ".json")).read_text())
            turns = [Turn(**p) for p in doc["turns"]]
            p = pointing(
                rig,
                turns[-1].end,
                orientation(turns),
                c,
                velocity[2] - velocity[1],
                n,
                seed,
                settings["free_roll"],
            )
            doc["trim"].append(c)
            doc["turns"].append(asdict(p))
        else:
            before, reset, n, seed = t
            doc = json.loads((folder / "brake" / (before + ".json")).read_text())
            turns = [Turn(**p) for p in doc["turns"]]
            p = finish(
                rig,
                turns[-1].end,
                orientation(turns),
                settings["goal"],
                n,
                seed,
                bool(reset),
                settings["reserve"],
            )
            doc["turns"].append(asdict(p))
            doc.update(reset=bool(reset), **settings)
        write_json(file, doc)
        return dict(stage=stage, name=name, valid=True, time_s=p.duration(), gap_m=p.gap_m, error=None)
    except ValueError as e:
        return dict(stage=stage, name=name, valid=False, time_s=None, gap_m=None, error=str(e))


def build(
    folder, workers=12, *, goal=FINAL, mid=VELOCITIES[1], free_roll=True, reserve=0.15, quick=False
):
    if not 0 <= reserve < 0.5 or not np.isfinite([goal, mid]).all():
        raise ValueError("Invalid goal, velocity or reserve")
    targets = VELOCITIES.copy()
    targets[1] = mid
    for dv in np.diff(targets, axis=0):
        direction(dv)
    config = dict(velocity=targets.tolist(), goal=list(goal), reserve=reserve, free_roll=free_roll)
    log = []
    with ProcessPoolExecutor(max_workers=workers) as pool:

        def batch(stage, jobs):
            (folder / stage).mkdir(exist_ok=True, parents=True)
            result = list(pool.map(worker, [(stage, folder, t, config) for t in jobs]))
            log.extend(result)
            write_json(folder / "attempts.json", dict(settings=config, runs=log))
            valid = [r for r in result if r["valid"]]
            print(f"{stage}: {len(valid)} / {len(jobs)} feasible", flush=True)
            if not valid:
                raise ValueError(f"No acceptable {stage} paths at this search budget")
            return sorted(valid, key=lambda x: x["time_s"])

        pairs = PAIRS if not quick else [("near90", "near90")]
        redirect = batch("redirect", [(a, b, n, i) for a, b in pairs for n, i in SEEDS])
        jobs = []
        for a, b in pairs:
            best = [x["name"] for x in redirect if x["name"].startswith(a + "_" + b + "_")][
                : 2 if a == b else 1
            ]
            after = [b] if a == b else (["full90", "quick90"] if a == "quick90" else ["full90"])
            jobs.extend((pre, c, n, i) for pre in best for c in after for n, i in SEEDS)
        brakes = batch("brake", jobs)
        if quick:
            brakes = brakes[:2]
        # Matched budgets for a free resting shape and a forced return.
        final = batch(
            "settle",
            [
                (x["name"], reset, n, i)
                for x in brakes
                for reset in (0, 1)
                for n, i in ((5, 0), (7, 1), (7, 2), (8, 3))
            ],
        )
        write_json(folder / "families.json", dict(**config, paths=[x["name"] for x in final]))
    return final


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, default=BASE / "search")
    p.add_argument("--workers", type=int, default=12)
    p.add_argument("--quick", action="store_true", help="Search near-parallel trims only")
    p.add_argument("--fixed-roll", action="store_true")
    p.add_argument("--goal", nargs=3, type=float, metavar=("Z", "Y", "X"), default=FINAL)
    p.add_argument("--mid", nargs=3, type=float, metavar=("VX", "VY", "VZ"), default=VELOCITIES[1])
    p.add_argument("--reserve", type=float, default=0.15)
    a = p.parse_args()
    build(
        a.out,
        a.workers,
        goal=a.goal,
        mid=a.mid,
        free_roll=not a.fixed_roll,
        reserve=a.reserve,
        quick=a.quick,
    )


if __name__ == "__main__":
    main()
