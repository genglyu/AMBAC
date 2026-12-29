"""Five registered machines, unchanged 30-degree request and coast checks.

Re-solve each budget independently. Agreement of the geometric curves is
checked after both integrations and delegated execution, not assumed.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from time import perf_counter

import mujoco as mj
import numpy as np
import scipy
from scipy.spatial.transform import Rotation

from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest, replay
from ambac.twin.control.records import sources
from ambac.twin.controller import solve
from ambac.twin.design_data import DATA, ORDER
from ambac.twin.ms_comparison import DEADLINE, TARGET
from ambac.twin.ms_trim import FLIGHT

BUDGETS = {"rated": None, "plant": 1.0, "half": 0.5}


def request(key, budget="rated"):
    limits = dict(time_s=DEADLINE, min_margin=0.01)
    share = BUDGETS[budget]
    if share is not None:
        limits["peak_power_kW"] = share * DATA[key]["generator_kW"]
    return dict(
        state=dict(vehicle=key + FLIGHT[key][0]),
        goal=dict(attitude_wxyz=TARGET.as_quat(scalar_first=True).tolist()),
        options=dict(mode="ambac", search="spline", bounds=limits),
    )


def validate(r):
    a = r["chosen"]
    b = r["refined"]
    if (
        a["name"] != "ambac-spline"
        or a != r["forecast"]
        or r["weftlark"]["outcome"] != "success"
        or abs(b["step_s"] * 2 - a["step_s"]) > 1.0e-10
        or any(z["fuel_kg"] or z["peak_jet"] or z["time_s"] > DEADLINE + 1e-7 for z in (a, b))
        or any(abs(z["coast_s"] - 2) > 1e-7 or z["path_margin"] < 0.009999 for z in (a, b))
        or any(max(z["peak_torque"], z["peak_rate"]) > 1.000001 for z in (a, b))
    ):
        raise ValueError("Different forecast, load limit, valves or coast")
    return a, b


def run(arg):
    dest, key, budget, peers = arg
    job = request(key, budget)
    folder = dest / key / budget
    before = perf_counter()
    solution = solve(job)
    elapsed = perf_counter() - before
    r = solution.report
    a, b = validate(r)
    solution.save(folder)
    z = solution.trajectory
    t = z["t"]
    coast = t >= a["time_s"] - 1.0e-8
    error = (TARGET.inv() * Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)).magnitude()
    if (
        z["u"].any()
        or z["tau"][coast].any()
        or np.rad2deg(error[coast].max()) > 0.001
        or np.linalg.norm(z["H"], axis=1).max() > 0.002
        or np.linalg.norm(z["com"] - z["com"][0], axis=1).max() > 0.0001
    ):
        raise ValueError("Invalid physical outcome")
    for peer in peers:
        if replay(folder, peer) != r["weftlark"]:
            raise ValueError("Inconsistent receiver")
    # Keep exact planning inputs and both sets of measurements, once per condition.
    controls = {k: a[k] for k in ("offsets_rad", "clock_coefficients")}
    report = dict(
        vehicle=key,
        budget=budget,
        job=job,
        mass_kg=r["before"]["mass_kg"],
        wall_s=elapsed,
        planned_shape=digest(controls),
        model=file_digest(folder / "plant.xml"),
        record=file_digest(folder / "flight.npz"),
        request=file_digest(folder / "request.json"),
        run=r["weftlark"]["run"],
        events=r["weftlark"]["events"],
        writes=r["weftlark"]["writes"],
        independently_checked=r["weftlark"]["assessment"],
        nominal={k: v for k, v in a.items() if k not in controls},
        refined={k: v for k, v in b.items() if k not in controls},
        travel_rad=float(abs(np.diff(z["qpos"][:, 7:], axis=0)).sum()),
        peak_hull_rate_deg_s=float(np.rad2deg(np.linalg.norm(z["qvel"][:, 3:6], axis=1)).max()),
        com_m=float(np.linalg.norm(z["com"], axis=1).max()),
    )
    write(folder / "result.json", report)
    print(
        key, budget, a["time_s"], b["work_kJ"], b["peak_power_kW"], r["weftlark"]["outcome"], flush=True
    )
    return report, controls


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--peer", action="append", type=Path, default=[])
    p.add_argument("--workers", type=int, default=1)
    args = p.parse_args()
    args.output.mkdir(parents=True)
    work = [
        (args.output, k, b, args.peer)
        for b in BUDGETS
        for k in ("zeong", "oggo", "ball", "rx78", "zaku")
    ]
    with ProcessPoolExecutor(args.workers) as pool:
        done = list(pool.map(run, work))
    if len({a["run"] for a, _ in done}) != len(work):
        raise ValueError("Repeated run")
    report = dict(
        method=file_digest(Path(__file__)),
        solver=sources(
            "spline.py",
            "spline_clearance.py",
            "spline_clock.py",
            "planning.py",
            "tracking.py",
            "evidence.py",
        ),
        engine=mj.__version__,
        numpy=np.__version__,
        scipy=scipy.__version__,
        receivers=[file_digest(p) for p in args.peer],
        vehicles={},
    )
    for key in ORDER:
        group = [(r, coeff) for r, coeff in done if r["vehicle"] == key]
        if len({(r["planned_shape"], r["model"]) for r, _ in group}) != 1:
            raise ValueError("A power comparison requires identical shapes and clocks")
        report["vehicles"][key] = dict(
            controls=group[0][1],
            trials={r["budget"]: r for r, _ in group},
        )
    write(args.output / "maneuvers.json", report)


if __name__ == "__main__":
    main()
