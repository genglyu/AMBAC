"""Separate shape, phase clock and overall speed using the registered flight simulator.

The tests are predictions with no delegation. Do not infer time optimality
from this finite comparison, or treat the old nominal clocks as speed limits.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.model import NoSolution
from ambac.twin.control.spline_clock import Curve
from ambac.twin.control.tracking import Candidate, Oriented, evaluate
from ambac.twin.design_data import ORDER
from ambac.twin.flight import PERIOD
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import DEADLINE, TARGET, Slower, dry_candidate
from ambac.twin.ms_trim import FLIGHT
from ambac.twin.pace import Timed
from scripts.conference.matched import baseline


def ceil_period(t):
    return float(PERIOD * np.ceil(t / PERIOD - 1e-9))


def measure(task, path, duration):
    req, ch, original = task
    # Some reference objects use their original duration internally.
    # Change all derivatives by the same factor as in ms_comparison.
    c = replace(original, T=duration, path=Slower(original), res=12)
    rows = []
    rejected = []
    for fine in (False, True):
        try:
            result, z = evaluate(req, ch, c, fine=fine)
            lo, hi = c.rig.range
            q = z["qpos"][:, 7:]
            t = z["t"]
            margin = np.min(np.minimum(q - lo, hi - q) / (hi - lo))
            if (
                margin < 0.01 - 1e-6
                or z["u"].any()
                or z["tau"][t >= duration - 1e-7].any()
                or abs(result["coast_s"] - 2.0) > 1e-7
            ):
                raise ArithmeticError("Invalid joint reserve, thrust or coast")
            rows.append(
                dict(
                    **result,
                    path_margin=float(margin),
                    peak_hull_deg_s=float(np.rad2deg(np.linalg.norm(z["qvel"][:, 3:6], axis=1)).max()),
                    travel_rad=float(np.sum(abs(np.diff(q, axis=0)))),
                )
            )
        except ArithmeticError as exc:
            if not isinstance(exc, NoSolution) and str(exc) != "Smooth path needs contact feedback":
                raise
            rejected.append(dict(resolution=c.res * (2 if fine else 1), reason=str(exc)))
    if rejected:
        return dict(
            passed=False,
            attempted_s=duration,
            rows=rows,
            rejected=rejected,
            reason=" / ".join(dict.fromkeys(r["reason"] for r in rejected)),
        )
    np.savez_compressed(
        path,
        **{k: z[k][::24] for k in ("t", "qpos", "qvel", "tau", "H", "com", "u")},
        names=np.asarray(c.rig.names),
    )
    return dict(passed=True, attempted_s=duration, rows=rows, trace=file_digest(path))


def trial(task):
    out, key, data, reference = task
    name = key + FLIGHT[key][0]
    req, r, ch, inv = initial(name)
    req = replace(req, target=TARGET)
    trial = data["trials"]["rated"]
    base = trial["refined"]
    params = data["controls"]
    if digest(params) != trial["planned_shape"] or name != trial["job"]["state"]["vehicle"]:
        raise ValueError("Unexpected calibration or coefficients")
    curve = Curve(inv, TARGET, params["offsets_rad"])
    timed = Timed(curve, params["clock_coefficients"])
    variable = Candidate("spline", r, Oriented(timed, ch.x.R, ch.x.com), base["time_s"], 0, True, 12, {})
    uniform = replace(variable, name="uniform", path=Oriented(curve, ch.x.R, ch.x.com))
    constant = ceil_period(base["uniform_at_limit_s"])
    old = dry_candidate(name)
    if abs(old.T - float(reference["time_s"])) > 1e-6:
        raise ValueError("Different reference clock")
    candidates = {"published": old, "uniform": uniform, "variable": variable}
    report = dict(vehicle=key, original=reference["id"], controls=trial["planned_shape"])
    for label, c in candidates.items():
        results = {}
        # The fastest uniform clock allowed by the planner's sampled
        # speed and torque limits is checked independently of the 18 s test.
        first = constant if label == "uniform" else c.T
        for kind, duration in (("own", first), ("common", DEADLINE)):
            result = measure((req, ch, c), out / f"{key}-{label}-{kind}.npz", duration)
            results[kind] = result
            print(key, label, kind, duration, result.get("reason", "pass"), flush=True)
        if not results["own"]["passed"]:
            raise ArithmeticError(f"Failed reference for {key} {label}: {results['own']}")
        witness = results["own"]["rows"][-1]
        if label != "uniform":
            target = base if label == "variable" else reference
            if not np.isclose(witness["work_kJ"], float(target["work_kJ"]), rtol=5e-5):
                raise ValueError("Wrong path")
        scale = first / DEADLINE
        predicted = dict(
            work_kJ=witness["work_kJ"] * scale**2,
            peak_torque=witness["peak_torque"] * scale**2,
            peak_rate=witness["peak_rate"] * scale,
        )
        results["predicted_common"] = predicted
        if results["common"]["passed"]:
            measured = results["common"]["rows"][-1]
            if any(not np.isclose(measured[k], v, rtol=0.0005) for k, v in predicted.items()):
                raise ValueError("Time-scaling discrepancy")
        elif max(predicted["peak_torque"], predicted["peak_rate"]) < 1:
            raise ArithmeticError("Unexpected failure for a dilated trajectory")
        report[label] = results
    write(out / (key + ".json"), report)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--source", type=Path, required=True)
    p.add_argument("--workers", type=int, default=1)
    a = p.parse_args()
    a.output.mkdir(parents=True)
    data = json.loads(a.source.read_text())["vehicles"]
    ref = baseline()
    with ProcessPoolExecutor(a.workers) as pool:
        trials = list(pool.map(trial, [(a.output, k, data[k], ref[k]) for k in ORDER]))
    write(
        a.output / "timing.json",
        dict(source=file_digest(a.source), method=file_digest(Path(__file__)), trials=trials),
    )


if __name__ == "__main__":
    main()
