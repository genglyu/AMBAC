"""Large-angle, closed-shape verification with no state resets between loops.

Replay a verified two-degree primitive N times, while accumulating the final
orientation on SO(3). The comparison uses the same target and requires the
same joint endpoint. Numerical drifts are measured in one long rollout.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.spatial.transform import Rotation

from .authority import DIRECTIONS
from .build import write
from .common import D2R
from .flight import flight
from .mobility import read, table
from .morph_loop import Repeat
from .morph_turn import FOLDER, rcs_run, setup
from .morphology import SPECS
from .slew import Stroke

ARCHIVE = FOLDER / "large"


def long_turn(job):
    key, i, deg, mode, resolution = job
    name = f"{key}_{i}_{deg}_{mode}_{resolution}"
    p, q, inv, rcs = setup(key)
    axis = DIRECTIONS[i]
    vector = axis * (deg * D2R)
    goal = Rotation.from_rotvec(vector)
    count = 0
    if mode == "rcs":
        z, s = rcs_run(rcs, q, vector, resolution)
        checkpoints = np.array([round(s["total_s"] / s["step_s"])])
        err_progress = None
    else:
        base = read(FOLDER / "loops" / f"{key}_{i:02}_closed_2_6.json")
        if deg % 2:
            raise ValueError("Expected a multiple of two degrees")
        count = base["repeats"] * (deg // 2)
        stroke = Stroke(inv.rig, inv.conn, base["keys_rad"], Rotation.from_rotvec(vector / count), q0=q)
        plan = Repeat(stroke, count)
        z, s = flight(inv.rig, plan, plan.T, settle=0.0, resolution=resolution, passive=True)
        if z["u"].any():
            raise AssertionError("Passive validation")
        checkpoints = round(stroke.T / s["step_s"]) * np.arange(1, count + 1)
        current = Rotation.from_quat(z["qpos"][checkpoints, 3:7], scalar_first=True)
        targets = Rotation.from_rotvec(np.arange(1, count + 1)[:, None] * vector / count)
        err_progress = float((targets.inv() * current).magnitude().max() / D2R)
    gap = p.clearance(z["qpos"][:, 7:])
    err = float(
        (goal.inv() * Rotation.from_quat(z["qpos"][-1, 3:7], scalar_first=True)).magnitude() / D2R
    )
    reset = float(abs(z["qpos"][checkpoints, 7:] - q).max() / D2R)
    reached = bool(s["hold_pass"] and reset < 0.001 and err < 0.001)
    row = dict(
        id=name,
        key=key,
        mode=mode,
        axis=axis.tolist(),
        index=i,
        goal_deg=deg,
        count=count,
        resolution=resolution,
        reset_error_deg=reset,
        final_error_deg=err,
        max_loop_error_deg=err_progress,
        clearance_m=gap,
        passed=reached,
        **{
            k: s[k]
            for k in (
                "route_s",
                "total_s",
                "drift_s",
                "peak_rate_deg_s",
                "work_kJ",
                "fuel_kg",
                "speed_frac",
                "torque_frac",
                "jet_frac",
                "reserve",
                "peak_power_kW",
                "path_error_deg",
                "hold_error_deg",
                "hold_rate_deg_s",
                "hold_speed_m_s",
                "hold_error_m",
                "P_error_Ns",
                "H_error_Nms",
                "energy_error_J",
            )
        },
    )
    write(ARCHIVE / (name + ".json"), row)
    # Store actual 25 Hz samples plus the dense maximum errors above.
    if resolution == 6:
        stride = round(0.04 / s["step_s"])
        np.savez_compressed(
            ARCHIVE / (name + ".npz"),
            **{
                k: z[k][::stride]
                for k in ("t", "qpos", "qvel", "com", "velocity", "H", "tau", "u", "integrals")
            },
        )
    print(
        name,
        count,
        round(s["total_s"], 3),
        round(s["work_kJ"], 3),
        round(s["fuel_kg"], 3),
        s["hold_error_deg"],
        reached,
        flush=True,
    )
    return row


def scan(workers=5, reuse=False):
    ARCHIVE.mkdir(exist_ok=True, parents=True)
    tasks = [
        (k, i, a, m, r)
        for i, a in [(8, 30), (13, 90)]
        for k in SPECS
        for m in ("rcs", "ambac")
        for r in (6, 8)
    ]

    def path(job):
        return ARCHIVE / ("_".join(map(str, job)) + ".json")

    with ProcessPoolExecutor(workers) as pool:
        list(pool.map(long_turn, [j for j in tasks if not (reuse and path(j).is_file())]))
    rows = [read(path(j)) for j in tasks]
    write(ARCHIVE / "summary.json", rows)
    table(ARCHIVE / "summary.csv", rows)
    if not all(r["passed"] for r in rows):
        raise ArithmeticError("Large-angle rollout")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=5)
    ap.add_argument("--reuse", action="store_true")
    scan(**vars(ap.parse_args()))
