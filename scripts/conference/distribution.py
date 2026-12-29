"""Sensitivity to forearm mass at fixed gross mass, geometry and motor limits.

Design-side experiments with a known physical model, no execution mandate.
Track the original shape in 18 s, then plan twice for the original target.
The first comparison keeps the shape and the second keeps the task.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import copy
from dataclasses import replace
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.spatial import integrate
from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.model import Snapshot
from ambac.twin.control.spline import candidate
from ambac.twin.control.spline_clearance import Field
from ambac.twin.control.spline_clock import Curve, clamped
from ambac.twin.control.tracking import Candidate, Oriented, capture, evaluate, inverse
from ambac.twin.design_data import ORDER
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import DEADLINE, TARGET
from ambac.twin.ms_trim import FLIGHT
from ambac.twin.pace import Timed
from ambac.twin.slew import omega
from scripts.conference.authority import redistribute
from scripts.conference.media import OUT, read

FRACTIONS = (0.0, -0.01, 0.01, 0.03, 0.05)
METHODS = ("original", "fresh", "warm")
KEYS = (
    "step_s",
    "coast_s",
    "hold_rate_deg_s",
    "joint_drift_deg",
    "hold_error_m",
    "velocity_error_m_s",
    "work_kJ",
    "peak_power_kW",
    "peak_rate",
    "peak_torque",
    "path_margin",
    "max_P_error_Ns",
    "max_H_error_Nms",
)
_field = None


def design(key, fraction):
    name = key + FLIGHT[key][0]
    job, original, _, _ = initial(name)
    plant = copy(job.craft.plant)
    plant.model = model = copy(original.m)
    if fraction:
        redistribute(model, fraction)
    craft = replace(job.craft, plant=plant)
    req = replace(job, craft=craft, target=TARGET, search="spline", bounds={"min_margin": 0.01})
    rig = craft.vehicle("native")
    if abs(rig.mass - original.mass) > 1e-7:
        raise ArithmeticError("Total mass changed")
    if any(
        not np.array_equal(getattr(original, k), getattr(rig, k)) for k in ("effort", "speed", "range")
    ):
        raise ArithmeticError("Limits changed")
    state = Snapshot.start(req, rig)
    return req, capture(craft, rig, state), inverse(craft, rig, craft.q)


def fixed_path(inv, checkpoint, controls):
    points = np.array(controls["offsets_rad"])
    spline = clamped(points)
    phase = np.linspace(0.0, 1.0, 400 * len(points) + 1)
    end = integrate(omega(inv.conn, inv.q0 + spline(phase), spline(phase, 1)))
    reference = Curve(inv, end, points)
    path = Timed(reference, np.array(controls["clock_coefficients"]))
    path = Oriented(path, checkpoint.x.R, checkpoint.x.com)
    return Candidate("ambac-spline", inv.rig, path, DEADLINE, 0.0, True, 12, controls), end


def measure(job, ch, motion, expected):
    record = dict(duration_s=motion.T, predicted_rotvec_deg=np.rad2deg(expected.as_rotvec()).tolist())
    for fine in (False, True):
        # Audit stop and tracking relative to the predicted endpoint. Separately
        # score the *original task* using the actual positions, including coast.
        row, z = evaluate(replace(job, target=expected), ch, motion, fine=fine)
        coast = z["t"] >= motion.T - 1e-8
        if (
            z["u"].any()
            or z["tau"][coast].any()
            or row["coast_s"] < 2 - 1e-8
            or not np.isclose(z["t"][coast][0], motion.T)
        ):
            raise ArithmeticError("Missing unpowered coast")
        R = Rotation.from_quat(z["qpos"][coast, 3:7], scalar_first=True)
        diff = np.rad2deg((job.target.inv() * R).magnitude())
        record["refined" if fine else "nominal"] = dict(
            **{k: row[k] for k in KEYS},
            rotvec_deg=np.rad2deg(R[0].as_rotvec()).tolist(),
            angle_deg=float(np.rad2deg(R[0].magnitude())),
            prediction_error_deg=row["target_error_deg"],
            task_error_deg=float(np.max(diff)),
        )
    record["task_passed"] = bool(
        max(record[r]["task_error_deg"] for r in ("nominal", "refined")) <= 0.001
    )
    record["on_time"] = record["task_passed"] and motion.T <= DEADLINE + 1e-8
    return record


def run(task):
    global _field
    source, key, fraction, params, out = task
    label = f"{key}_{round(fraction * 100):+03d}"
    p = out / f"{label}.json"
    if p.exists():
        cached = read(p)
        if cached["source"] != source or cached["vehicle"] != key or cached["shift"] != fraction:
            raise ValueError("Stale partial result")
        return cached
    job, ch, inv = design(key, fraction)
    m = inv.rig.m
    if key == "zeong" and _field is None:
        _field = Field.build(inv)
    item = dict(
        source=source,
        vehicle=key,
        shift=fraction,
        model=job.craft.name,
        mass_kg=float(inv.rig.mass),
        hull_kg=float(m.body("hull").mass[0]),
        forearms_kg=sum(float(m.body(name).mass[0]) for name in ("fore_l", "fore_r")),
        com_offset_m=(-ch.x.pos[:3]).tolist(),
        original_controls=digest(params),
    )
    for method in METHODS:
        stage = "generate"
        try:
            if method == "original":
                motion, end = fixed_path(inv, ch, params)
            else:
                warm = params["offsets_rad"] if method == "warm" else None
                motion = candidate(job, ch, inv, field=_field if key == "zeong" else None, start=warm)
                end = TARGET
            stage = "audit"
            result = measure(job, ch, motion, end)
            if method != "original":
                result["controls"] = {k: motion.detail[k] for k in params}
        except (ArithmeticError, ValueError) as exc:
            result = dict(task_passed=False, on_time=False, stage=stage, reason=str(exc))
        item[method] = result
        print(
            label,
            method,
            result.get("duration_s"),
            result.get("reason") or result["refined"]["task_error_deg"],
            flush=True,
        )
    write(p, item)
    return item


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    files = [OUT / "data" / s for s in ("sphere.json", "shapes.json")]
    content = dict(
        engine=mj.__version__,
        method=file_digest(Path(__file__)),
        sources=[file_digest(f) for f in files],
        dependencies={
            f.name: file_digest(f)
            for f in [
                Path(__file__).with_name("authority.py"),
                OUT.parents[1] / "ambac/twin/control/spline.py",
                OUT.parents[1] / "ambac/twin/control/spline_clock.py",
            ]
        },
    )
    trials = read(files[0])["results"]
    catalogue = read(files[1])["trajectories"]
    tasks = []
    for f in FRACTIONS:
        for k in ("zeong", "oggo", "ball", "zaku", "rx78"):
            c = catalogue[f"{k}-08"]
            row = trials[c["index"]]
            params = {field: c[field] for field in ("offsets_rad", "clock_coefficients")}
            if not (row["axis"] == 8 and row["vehicle"] == k and row["controls"] == digest(params)):
                raise ValueError("Motion inconsistent with first-round calibration")
            tasks.append((digest(content), k, f, params, args.output))
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(run, tasks))
    rows.sort(key=lambda r: (ORDER.index(r["vehicle"]), r["shift"]))
    for row in rows:
        if not row["shift"] and not (row["fresh"]["task_passed"] and row["original"]["task_passed"]):
            raise ArithmeticError("Unmatched baseline")
    write(args.output / "distribution.json", dict(**content, results=rows))


if __name__ == "__main__":
    main()
