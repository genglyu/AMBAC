"""Counterfactual successors from identical, unedited MuJoCo cutoff states."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import replace

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from .continuation import Transfer
from .experiment import save_csv
from .origin_controls import DEST
from .origin_study import BASE, initial_state, record, restore, write_json
from .spatial import rotation

CARRIERS = ("no_margin", "early", "reserve15", "reserve20", "bias05", "bias20", "bias50", "closed")
AXES = {
    "x+": (1, 0, 0),
    "x-": (-1, 0, 0),
    "y+": (0, 1, 0),
    "y-": (0, -1, 0),
    "z+": (0, 0, 1),
    "z-": (0, 0, -1),
    "xyz+": (1, 1, 1),
    "xyz-": (-1, -1, -1),
}
OPTIONS = replace(BASE, refine=48, multistart=False)


def branch_point(name):
    rec = json.loads((DEST / "plans" / (name + ".json")).read_text())
    task, c = restore(rec)
    d = initial_state(task)
    task.verify(c, c.plan.name, steps=2000, state=d)
    m = task.conn.m
    kind = mj.mjtState.mjSTATE_INTEGRATION
    state = np.empty(mj.mj_stateSize(m, kind))
    mj.mj_getState(m, d, state, kind)
    return state


def successor(name, state, direction, steps=1400, thorough=False):
    from .origin import dexterous

    m = dexterous()
    d = mj.MjData(m)
    mj.mj_setState(m, d, state, mj.mjtState.mjSTATE_INTEGRATION)
    start = rotation(d.qpos[3:7])
    axis = np.array(AXES[direction])
    goal = start * Rot.from_rotvec(20.0 * axis / np.linalg.norm(axis), degrees=True)
    task = Transfer(goal, start, d.qpos[7:], options=OPTIONS, plant=m)
    # All paths face the same follow-up task, including 10% terminal slack.
    label = name + "_" + direction
    try:
        if not thorough:
            task.trial(direct=True)
            task.trial(amplitude=0.05)
            task.trial(amplitude=0.62)
        if not task.candidates:
            task.search(quick=False)
        r = task.run(label, steps=steps, state=d)
    except ValueError:
        task.options = replace(OPTIONS, refine=65, multistart=True)
        task.search()
        r = task.run(label, steps=steps, state=d)
    return record(task, r)


def polish(name, state, direction, seeds):
    """Try the other carriers' paths as warm starts for a difficult successor."""
    from .origin import dexterous

    m = dexterous()
    d = mj.MjData(m)
    mj.mj_setState(m, d, state, mj.mjtState.mjSTATE_INTEGRATION)
    start = rotation(d.qpos[3:7])
    axis = np.array(AXES[direction])
    goal = start * Rot.from_rotvec(20.0 * axis / np.linalg.norm(axis), degrees=True)
    task = Transfer(goal, start, d.qpos[7:], options=replace(OPTIONS, refine=62), plant=m)
    for shape in seeds:
        task.trial(seed_keys=shape)
    if not task.candidates:
        return None
    for c in sorted(task.candidates, key=task.score)[:2]:
        task.trial(seed_keys=c.plan.keys, n=40, iterations=36)
    try:
        result = task.run(name + "_" + direction, steps=1400, state=d)
        return record(task, result)
    except ValueError:
        return None


def second_pass(path, workers):
    # Freeze the entire first pass before running independent retries.
    snapshot = {f.stem: json.loads(f.read_text()) for f in path.glob("*.json")}
    missing = []
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs = {}
        for axis in AXES:
            roots = [snapshot.get(c + "_" + axis) for c in CARRIERS]
            seeds = [
                r["plan"]["keys"]
                for r in roots
                if r and r["stats"]["source"] == "curve" and r["plan"]["cycles"] == 1
            ]
            for name, r in zip(CARRIERS, roots, strict=True):
                old = r["stats"]["duration_s"] if r else np.inf
                if old < 1.50:
                    continue
                state = np.load(path / (name + ".npy"))
                if r is None:
                    missing.append(name + "_" + axis)
                jobs[pool.submit(polish, name, state, axis, seeds)] = (name + "_" + axis, old)
        for future in as_completed(jobs):
            label, old = jobs[future]
            rec = future.result()
            if rec is not None and rec["stats"]["duration_s"] < old:
                print(label, old, "=>", rec["stats"]["duration_s"], flush=True)
                write_json(path / (label + ".json"), rec)
                if label in missing:
                    missing.remove(label)
    if missing:
        raise ValueError(f"Unsolved successors {missing}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=12)
    p.add_argument("--only", nargs="+", choices=CARRIERS)
    p.add_argument("--polish-only", action="store_true")
    args = p.parse_args()
    path = DEST / "branches"
    path.mkdir(exist_ok=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs = {}
        for name in [] if args.polish_only else args.only or CARRIERS:
            state = branch_point(name)
            np.save(path / (name + ".npy"), state)
            for axis in AXES:
                jobs[pool.submit(successor, name, state, axis)] = (name, axis)
        for job in as_completed(jobs):
            name, axis = jobs[job]
            try:
                rec = job.result()
                write_json(path / (rec["plan"]["name"] + ".json"), rec)
                print(
                    name, axis, round(rec["stats"]["duration_s"], 4), rec["stats"]["source"], flush=True
                )
            except Exception as exc:
                print(name, axis, repr(exc), flush=True)
                (path / (name + "_" + axis + ".json")).unlink(missing_ok=True)
    if not args.only:
        second_pass(path, args.workers)
    if all((path / (name + "_" + axis + ".json")).is_file() for name in CARRIERS for axis in AXES):
        rows = [
            dict(
                origin=name,
                direction=axis,
                **json.loads((path / (name + "_" + axis + ".json")).read_text())["stats"],
            )
            for name in CARRIERS
            for axis in AXES
        ]
        save_csv(DEST / "branches.csv", rows)


if __name__ == "__main__":
    main()
