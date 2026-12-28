"""Reintegrate archived joint commands under the current engineering model."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import mujoco as mj
import numpy as np

from .branches import AXES, CARRIERS
from .experiment import save_csv
from .orbit import circuit
from .origin import ARMATURE
from .origin_controls import DEST
from .origin_study import CASES, export, initial_state, restore, save_trace, write_json
from .origin_verify import bound_gap


def replay(job):
    group, name, parent, refresh = job
    path = DEST / group / (name + ".json")
    rec = json.loads(path.read_text())
    z, c = restore(rec)
    m = z.conn.m
    old = rec["stats"]
    steps = round(old["duration_s"] / (old["dt_s"] * c.plan.cycles))
    d = initial_state(z)
    kind = mj.mjtState.mjSTATE_INTEGRATION
    if parent:
        mj.mj_setState(m, d, np.load(DEST / "branches" / (parent + ".npy")), kind)
    try:
        r = z.verify(c, name, steps=steps, state=d)
    except AssertionError as exc:
        if not refresh or "requested_torque_Nm" not in str(exc):
            raise
        # Re-time only the time coordinate, preserving the recorded joint path.
        d = initial_state(z)
        if parent:
            mj.mj_setState(m, d, np.load(DEST / "branches" / (parent + ".npy")), kind)
        c.plan = replace(c.plan, duration=c.plan.duration * 1.008)
        r = z.verify(c, name, steps=steps, state=d)
        print("retimed", name, flush=True)
    s = r.stats
    summary = dict(
        name=name,
        source=group,
        armature=ARMATURE,
        work_J=s["positive_work_J"],
        duration_s=s["duration_s"],
        hold_error_deg=s["hold_error_deg"],
        hold_omega_deg_s=s["hold_omega_deg_s"],
        gap_m=s["min_clearance_m"],
    )
    if refresh:
        from dataclasses import asdict

        rec.update(stats=s, armature_kg_m2=ARMATURE, plan=asdict(r.plan))
        if group == "plans":
            save_trace(DEST / "traces" / (name + ".npz"), r)
            if name in CARRIERS:
                state = np.empty(mj.mj_stateSize(m, kind))
                mj.mj_getState(m, d, state, kind)
                np.save(DEST / "branches" / (name + ".npy"), state)
        elif group == "branches":
            save_trace(DEST / "branches" / (name + ".npz"), r, 120)
        elif group == "mobility":
            rec["clearance"] = bound_gap(m, r.plan, s["min_clearance_m"])
        write_json(path, rec)
    else:
        for key, eps in [
            ("positive_work_J", 0.25),
            ("propellant_kg", 0.0001),
            ("min_clearance_m", 1e-5),
            ("hold_error_deg", 1e-4),
        ]:
            if abs(old[key] - s[key]) > eps:
                raise ValueError(f"{name} {key} mismatch")
    return summary


def tables():
    import csv

    export()
    path = DEST / "branches"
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
    file = DEST / "mobility" / "summary.csv"
    rows = list(csv.DictReader(file.open()))
    for row in rows:
        rec = json.loads((file.parent / (row["name"] + ".json")).read_text())
        for k in row.keys() & rec["stats"].keys():
            row[k] = rec["stats"][k]
        row["gap_lower_m"] = rec["clearance"]["gap_lower_m"]
    save_csv(file, rows)
    pair = json.loads((DEST / "orbit" / "circle.json").read_text())["pair"]
    circuit(restore(pair[0])[0].options, [restore(x)[1] for x in pair])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=12)
    p.add_argument("--refresh", action="store_true", help="Update the corresponding data and reports")
    a = p.parse_args()
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        rows = list(pool.map(replay, [("plans", name, None, a.refresh) for name in CASES]))
        jobs = [("branches", name + "_" + axis, name, a.refresh) for name in CARRIERS for axis in AXES]
        jobs.extend(
            ("mobility", f.stem, None, a.refresh)
            for f in sorted((DEST / "mobility").glob("*.json"))
            if f.stem != "rank"
        )
        rows.extend(pool.map(replay, jobs))
    if a.refresh:
        tables()
    print(
        f"Reintegrated {len(rows)} archived plans, maximum hold error {max(r['hold_error_deg'] for r in rows):.4g} deg."
    )


if __name__ == "__main__":
    main()
