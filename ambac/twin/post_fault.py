"""Can the survivors make another move? Branch from measured recovery states.

All 26 axes start from the same post-coast checkpoint. Test one fuel-free
stroke and a fixed-shape RCS turn separately. A miss is not proof of
unreachability by another method.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import lru_cache

import numpy as np
from scipy.spatial.transform import Rotation

from .authority import DIRECTIONS
from .build import write
from .common import D2R
from .controller import (
    Checkpoint,
    Request,
    Snapshot,
    evaluate,
    inverse,
    passive_candidate,
    powered_candidate,
)
from .mobility import table
from .recovery import CASES, OUT

FOLDER = OUT / "next"


def limbs(key, case):
    side = "left_leg" if case == "leg" else "left_pod" if key == "oggo" else "left_arm"
    return {} if case == "intact" else {side: "locked" if case == "latched" else "missing"}


@lru_cache(maxsize=18)
def recovered(key, case):
    req = Request.parse({"state": {"vehicle": key, "limbs": limbs(key, case)}})
    with np.load(OUT / "records" / f"{key}_{case}_parallel.npz") as z:
        x = Snapshot.last(z)
    rig = req.craft.vehicle(q=x.q)
    inv = inverse(req.craft, rig, x.q)
    c = Checkpoint(
        x,
        x,
        None,
        dict(total_s=0.0, work_kJ=0.0, torque_frac=0.0, speed_frac=0.0, P_error_Ns=0.0, H_error_Nms=0.0),
        None,
    )
    req.position = x.com
    return req, rig, inv, c


def branch(job):
    key, case, axis, jets = job
    req, rig, inv, c = recovered(key, case)
    req = replace(req, target=c.x.R * Rotation.from_rotvec(DIRECTIONS[axis] * D2R))
    row = dict(key=key, case=case, index=axis, axis=DIRECTIONS[axis].tolist())
    try:
        if jets:
            p = powered_candidate(req, c, rig, inv)
        else:
            p = passive_candidate(req, c, rig, inv)
        m, z = evaluate(req, c, p)
        fine, _ = evaluate(req, c, p, fine=True)
        if axis == 8:
            destination = FOLDER / "rcs" if jets else FOLDER
            np.savez_compressed(
                destination / f"{key}_{case}_08.npz",
                **{k: z[k][:: p.res] for k in ("qpos", "qvel", "com", "velocity", "H", "tau", "t", "u")},
            )
        return dict(
            **row,
            passed=True,
            time_s=m["time_s"],
            work_kJ=m["work_kJ"],
            fuel_kg=m["fuel_kg"],
            error_deg=m["target_error_deg"],
            half_error_deg=fine["target_error_deg"],
            drift_deg=m["joint_drift_deg"],
            hold_rate_deg_s=m["hold_rate_deg_s"],
            margin=m["min_margin"],
            half_fuel_kg=fine["fuel_kg"],
            H_error_Nms=max(m["max_H_error_Nms"], fine["max_H_error_Nms"]),
            P_error_Ns=max(m["max_P_error_Ns"], fine["max_P_error_Ns"]),
        )
    except (ArithmeticError, ValueError) as err:
        return dict(**row, passed=False, reason="contact" if "Contact" in str(err) else str(err)[:140])


def run(workers=8, jets=False):
    folder = FOLDER / "rcs" if jets else FOLDER
    folder.mkdir(exist_ok=True, parents=True)
    jobs = [(k, c, i, jets) for k, c in CASES for i in range(26)]
    with ProcessPoolExecutor(workers) as pool:
        result = list(pool.map(branch, jobs, chunksize=4))
    write(folder / "rows.json", result)
    table(folder / "rows.csv", result, keys=list(dict.fromkeys(k for r in result for k in r)))
    summary = []
    for k, c in CASES:
        rows = [r for r in result if r["key"] == k and r["case"] == c]
        good = [r for r in rows if r["passed"]]
        summary.append(
            dict(
                key=k,
                case=c,
                verified=len(good),
                total=len(rows),
                median_s=float(np.median([r["time_s"] for r in good])) if good else None,
                median_fuel_kg=float(np.median([r["fuel_kg"] for r in good])) if good else None,
                max_error_deg=max(
                    (max(r["error_deg"], r["half_error_deg"]) for r in good), default=None
                ),
                missed=[r["index"] for r in rows if not r["passed"]],
            )
        )
    write(folder / "summary.json", summary)
    table(folder / "summary.csv", summary)
    print(json.dumps([(r["key"], r["case"], r["verified"]) for r in summary]))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=8)
    cli.add_argument("--mode", choices=["ambac", "rcs", "both"], default="both")
    args = cli.parse_args()
    for jets in (False, True):
        if args.mode in ("both", "rcs" if jets else "ambac"):
            run(args.workers, jets)
