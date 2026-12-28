"""Independent rest-to-rest SO(3) trials on the shared zero-momentum chassis."""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.spatial.transform import Rotation

from . import OUT
from .benchmark import inverse, stats, summarize
from .build import write
from .flight import flight
from .strategy import PREFERENCES, SEED
from .turn import Turn


def cases():
    cardinal = Rotation.from_rotvec(
        (np.eye(3)[:, None, :] * np.deg2rad([-90.0, 90.0, 180.0])[None, :, None]).reshape(-1, 3)
    )
    combined = Rotation.from_euler("ZYX", [[17, -21, 33], [-45, 81, 99], [179, 89, 134]], degrees=True)
    uniform = Rotation.random(36, rng=np.random.default_rng(SEED + 3))
    samples = Rotation.concatenate([cardinal, combined, uniform])
    return [(i, x.as_quat(scalar_first=True).tolist(), i % 4 == 2) for i, x in enumerate(samples)]


def verify(case, *, search=False, resolution=None):
    i, quat, reset = case
    key = "rx78" if i % 2 == 0 else "zaku"
    inv = inverse(key)
    goal = Rotation.from_quat(quat, scalar_first=True)
    loss = PREFERENCES["fast"] if search else None
    plan = Turn(inv.rig, goal, inv=inv, reset=reset, turn_loss=loss)
    if resolution is None:
        resolution = 6 if search else (4 if plan.T > 60 else 3)
    z, s = flight(inv.rig, plan, plan.T, passive=True, settle=0.0, resolution=resolution)
    result = summarize(inv.rig, z, s)
    end = float(np.rad2deg(abs(z["qpos"][-1, 7:] - z["qpos"][0, 7:]).max()))
    if search:
        info = plan.info["search"]
        result["choice"] = info["selected"]
        result["search_ms"] = info["search_ms"]
        result["predicted"] = min(x["J"] for x in info["options"])
        result["J"] = loss.total(s["total_s"], 0, s["work_kJ"])
    return dict(
        i=i,
        key=key,
        goal_wxyz=quat,
        angle_deg=float(np.rad2deg(goal.magnitude())),
        reset=reset,
        cycles=plan.count,
        hz=resolution * 100,
        posture_change_deg=end,
        **result,
    )


def run(workers=9, *, search=False, resolution=None):
    from functools import partial

    rows = []
    with ProcessPoolExecutor(workers) as pool:
        task = partial(verify, search=search, resolution=resolution)
        for i, r in enumerate(pool.map(task, cases())):
            rows.append(r)
            print(
                i,
                round(r["total_s"], 2),
                r["passed"],
                r["hold_error_m"],
                r["hold_error_deg"],
                flush=True,
            )
    summary = dict(
        cases=len(rows),
        passed=sum(r["passed"] for r in rows),
        **{
            k: stats([s[k] for s in rows])
            for k in [
                "reserve",
                "hold_error_deg",
                "hold_error_m",
                "hold_rate_deg_s",
                "total_s",
                "work_kJ",
                "fuel_kg",
            ]
        },
    )
    name = "orientations_search" if search else "orientations"
    if resolution is not None:
        name += f"_{100 * resolution}"
    write(OUT / (name + ".json"), dict(summary=summary, results=rows))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=9)
    p.add_argument("--optimize-turn", action="store_true")
    p.add_argument("--resolution", type=int, choices=range(1, 9))
    args = p.parse_args()
    run(args.workers, search=args.optimize_turn, resolution=args.resolution)
