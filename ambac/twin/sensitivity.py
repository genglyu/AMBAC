"""Perturb the assumed mass distribution without touching the visual models.

All 21 mass splits and the three layouts use the same 84 m COM path,
attitude, joint commands and time stamps. The controller knows each tested
plant. This is a parameter sensitivity experiment, not a state estimator.
"""

import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product

import mujoco as mj
import numpy as np

from . import OUT
from .build import write
from .effort import Vehicle
from .mechanical import GROSS
from .pace import RESERVE, Grid, Timed
from .path import Course, Path
from .strategy import RIGS
from .study import FLIGHTS, prefix, simulate

ARMS = (0.8, 1.0, 1.2)
LEGS = (0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3)
CASES = [(a, b, k, v) for a, b in product(ARMS, LEGS) for k, v in RIGS]


def mass_split(key, variant, arms, legs):
    vehicle = Vehicle(key, variant)
    m = vehicle.m
    factors = np.ones(m.nbody)
    for i in range(m.nbody):
        link = m.body(i).name
        if link.startswith(("upper_", "fore_")):
            factors[i] = arms
        if link.startswith(("thigh_", "shin_", "foot_")):
            factors[i] = legs
    hull = m.body("hull").id
    factors[hull] = 1.0 - (m.body_mass @ (factors - 1.0)) / m.body_mass[hull]
    if min(factors) <= 0:
        raise ValueError("Nonpositive body mass")
    m.body_mass[:] *= factors
    m.body_inertia[:] *= factors[:, None]
    mj.mj_setConst(m, vehicle.d)
    vehicle.d = mj.MjData(m)
    vehicle.mass = float(m.body_mass.sum())
    if not np.isclose(vehicle.mass, GROSS) or not np.isclose(m.body_subtreemass[hull], GROSS):
        raise ArithmeticError("Mass imbalance")
    return vehicle


def setup(case):
    a, b, key, variant = case
    return mass_split(key, variant, a, b), Path(key, Course(shared=True))


def capacity(task):
    case, coef = task
    rig, path = setup(case)
    return Grid(rig, path, n=481, count=len(coef)).assess(coef)


def verify(task):
    case, c = task
    a, b, key, variant = case
    v, p = setup(case)
    timed = Timed(p, c)
    _, s = simulate(v, timed)
    return dict(
        arms=a,
        legs=b,
        layout=prefix(key, variant),
        hull_kg=float(v.m.body("hull").mass[0]),
        **{
            k: s[k]
            for k in (
                "total_s",
                "distance_m",
                "speed_m_s",
                "fuel_kg",
                "work_kJ",
                "shoulder_kg",
                "leg_arc_deg",
                "torque_frac",
                "jet_frac",
                "reserve",
                "hold_error_m",
                "hold_error_deg",
                "hold_speed_m_s",
                "hold_rate_deg_s",
                "joint_drift_deg",
                "passed",
            )
        },
    )


def run(workers=9):
    nominal = np.array(json.loads((FLIGHTS / "rx78_common.json").read_text())["coefficients"])
    with ProcessPoolExecutor(workers) as pool:
        demand = list(pool.map(capacity, [(case, nominal) for case in CASES]))
        ratio = min(1.0, (1.0 - RESERVE) / max(demand))
        c = nominal * ratio
        rows = list(pool.map(verify, [(case, c) for case in CASES]))
    if not all(r["passed"] for r in rows) or len({r["total_s"] for r in rows}) != 1:
        raise AssertionError("Unverified sensitivity trial")
    comparisons = []
    for i in range(0, len(rows), 3):
        rx, z, kit = rows[i : i + 3]
        d = dict(
            arms=rx["arms"],
            legs=rx["legs"],
            zaku_minus_rx78_kg=z["fuel_kg"] - rx["fuel_kg"],
            kit_minus_zaku_kg=kit["fuel_kg"] - z["fuel_kg"],
        )
        print(*[round(v, 3) for v in d.values()])
        comparisons.append(d)
    write(
        OUT / "sensitivity.json",
        dict(
            coefficients=c.tolist(),
            factor=ratio,
            grid_load_before=demand,
            comparisons=comparisons,
            results=rows,
        ),
    )
    with (OUT / "sensitivity.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("pass", len(rows), rows[0]["total_s"], "s", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=9)
    run(p.parse_args().workers)
