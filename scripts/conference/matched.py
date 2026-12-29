"""Retime the five registered dry gestures to a common clock. Keep the full flight checks."""

import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from ambac.twin.ms_comparison import ASSETS, DEFAULT, TARGET, execute, load_case


def baseline():
    with (DEFAULT / "verified.csv").open() as f:
        rows = list(csv.DictReader(f))
    return {
        name: min(
            (r for r in rows if r["vehicle"] == name and r["kind"] == "dry"),
            key=lambda r: float(r["time_s"]),
        )
        for name in ORDER
    }


def verify(args):
    folder, reference, duration = args
    key = reference["vehicle"]
    print("start", key, flush=True)
    task = load_case(ASSETS, key, None)
    c = task[-1]
    if not c.passive or abs(c.T - float(reference["time_s"])) > 1e-7 or duration < c.T:
        raise ValueError("Different dry path or time compression")
    checks = []
    for factor in (1, 2, 4, 8):
        try:
            result = execute((task, ASSETS), key, None, duration, "off", c.res * factor, folder, True)
        except (ValueError, ArithmeticError) as error:
            checks.append(dict(factor=factor, passed=False, reason=str(error)))
            continue
        if result["fuel_kg"] != 0 or result["load"] > 1 + 1e-7:
            raise ArithmeticError("Changed propulsion or actuator envelope")
        path = folder / (result["id"] + ".npz")
        # The path is deterministic. Check the new end shape independently
        # against the saved original, allowing only small integration errors.
        with np.load(DEFAULT / (reference["id"] + ".npz")) as before, np.load(path) as after:
            if not np.array_equal(before["names"], after["names"]) or np.any(after["u"]):
                raise ArithmeticError("Actuation changed")
            end = float(np.rad2deg(np.max(abs(after["qpos"][-1, 7:] - before["qpos"][-1, 7:]))))
        if end > 0.001:
            raise ArithmeticError("End shape changed")
        checks.append(dict(factor=factor, passed=True, delta_shape_deg=end, **result))
        print(key, factor, result["work_kJ"], result["error_deg"], end, flush=True)
        if len(checks) >= 2 and checks[-2]["passed"]:
            break
    if len(checks) < 2 or not all(c["passed"] for c in checks[-2:]):
        raise ArithmeticError(f"Missing resolution pair for {key}: {checks}")
    scale = c.T / duration
    ratio = {
        field: checks[-1][field] / (float(reference[field]) * scale**2) - 1
        for field in ("load", "work_kJ")
    }
    report = dict(
        vehicle=key,
        original=reference["id"],
        reference_s=c.T,
        common_s=duration,
        original_work_kJ=float(reference["work_kJ"]),
        original_load=float(reference["load"]),
        relative_scaling_error=ratio,
        coarse_to_fine_work_fraction=checks[-2]["work_kJ"] / checks[-1]["work_kJ"] - 1,
        checks=checks,
        trace_sha256=file_digest(path),
    )
    write(folder / (key + ".json"), report)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--duration", type=float, default=90.0)
    p.add_argument("--workers", type=int, default=1)
    args = p.parse_args()
    args.output.mkdir(parents=True)
    source = baseline()
    with ProcessPoolExecutor(args.workers) as jobs:
        rows = list(jobs.map(verify, [(args.output, source[k], args.duration) for k in ORDER]))
    report = dict(
        source=file_digest(DEFAULT / "verified.csv"),
        code=file_digest(Path(__file__)),
        target_deg=TARGET.as_rotvec(degrees=True).tolist(),
        trials=rows,
    )
    write(args.output / "comparison.json", report)
    print(json.dumps({r["vehicle"]: r["checks"][-1]["work_kJ"] for r in rows}, indent=2))


if __name__ == "__main__":
    main()
