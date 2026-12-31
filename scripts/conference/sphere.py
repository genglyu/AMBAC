"""A fixed-budget 30 degree trial on every nonzero direction in {-1,0,1}^3.

No per-direction changes of seeds, knots or tuning. Only the first recipe
is the primary study. The reference vector (index 8) was used for tuning;
all other directions must remain in the denominator even on search failure.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.authority import DIRECTIONS
from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.spline import SETTINGS, candidate
from ambac.twin.control.spline_clearance import Field
from ambac.twin.control.tracking import evaluate
from ambac.twin.design_data import ORDER
from ambac.twin.fleet import catalogue_digest
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import DEADLINE, TARGET

# Cache only this immutable collision guide per worker, never a live backend.
_arm = None


def trial(task, start=None, knots=None):
    global _arm
    folder, key, index, interior, seed = task
    name = key
    target = Rotation.from_rotvec(DIRECTIONS[index] * np.pi / 6)
    if index == 8 and (TARGET.inv() * target).magnitude() > 1e-10:
        raise ValueError("Different benchmark axis")
    req, rig, ch, inv = initial(name)
    settings = SETTINGS[name]
    if knots is not None:
        settings = replace(settings, knots=knots)
    bounds = {"min_margin": 0.01}
    if interior is not None:
        settings = replace(settings, interior=interior + 0.005)
        bounds = {"min_margin": interior}
    if seed is not None:
        settings = replace(settings, seed=seed)
    req = replace(req, target=target, bounds=bounds, search="spline")
    if key == "zeong" and _arm is None:
        _arm = Field.build(inv)
    result = dict(
        vehicle=key,
        calibration=name,
        axis=index,
        direction=DIRECTIONS[index].tolist(),
        recipe=asdict(settings),
        reserve=bounds["min_margin"],
        tuned=index == 8,
        passed=False,
        on_time=False,
    )
    s = perf_counter()
    tag = folder / f"{key}-{index:02d}"
    stage = "shape_and_clock"
    try:
        c = candidate(req, ch, inv, recipe=settings, field=_arm if key == "zeong" else None, start=start)
        result.update(time_s=c.T, generated_s=perf_counter() - s)
        records = []
        for fine in (False, True):
            stage = "half_step" if fine else "forward"
            row, z = evaluate(req, ch, c, fine=fine)
            if row["peak_jet"] or z["u"].any() or z["tau"][z["t"] >= c.T - 1e-7].any():
                raise ValueError("Thrust or residual effort in unpowered test")
            records.append(
                {
                    k: row[k]
                    for k in (
                        "step_s",
                        "target_error_deg",
                        "coast_s",
                        "hold_rate_deg_s",
                        "joint_drift_deg",
                        "hold_error_m",
                        "velocity_error_m_s",
                        "work_kJ",
                        "peak_power_kW",
                        "clearance_m",
                        "peak_rate",
                        "peak_torque",
                        "path_margin",
                        "max_P_error_Ns",
                        "max_H_error_Nms",
                    )
                }
            )
        controls = {k: c.detail[k] for k in ("offsets_rad", "clock_coefficients")}
        result.update(
            passed=True,
            on_time=c.T <= DEADLINE + 1e-8,
            controls=digest(controls),
            nominal=records[0],
            refined=records[1],
        )
        write(tag.with_suffix(".controls.json"), controls)
        np.savez_compressed(
            tag.with_suffix(".npz"),
            **{k: z[k][::24] for k in ("t", "qpos", "qvel", "tau", "com", "H", "u")},
            names=np.asarray(rig.names),
        )
    except (ArithmeticError, ValueError) as exc:
        result.update(stage=stage, rejection=str(exc))
    result.update(wall_s=perf_counter() - s)
    write(tag.with_suffix(".json"), result)
    print(key, index, result.get("time_s"), result.get("rejection", "pass"), flush=True)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--reserve", type=float)
    p.add_argument("--seed", type=int)
    p.add_argument("--directions", nargs="+", type=int, choices=range(len(DIRECTIONS)))
    p.add_argument("--only", nargs="+", choices=ORDER)
    a = p.parse_args()
    a.output.mkdir(parents=True)
    work = [
        (a.output, k, i, a.reserve, a.seed)
        for i in (a.directions or range(len(DIRECTIONS)))
        for k in (a.only or ("zeong", "oggo", "ball", "rx78", "zaku"))
    ]
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(trial, work))
    report = {}
    for k in a.only or ORDER:
        group = [r for r in rows if r["vehicle"] == k]
        report[k] = dict(
            cases=len(group),
            passed=sum(r["passed"] for r in group),
            on_time=sum(r["on_time"] for r in group),
        )
    write(
        a.output / "sphere.json",
        dict(
            catalogue_sha256=catalogue_digest(),
            method=file_digest(Path(__file__)),
            angle_deg=30,
            deadline_s=DEADLINE,
            summary=report,
            results=rows,
        ),
    )
    print(report)


if __name__ == "__main__":
    main()
