"""Compare schedules and shoulder availability on the identical 3-D curve."""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .experiment import save_csv
from .omni_curve import fly_curve
from .omni_map import MOUNT, STANCES
from .verniers import OUT

CONFIGS = [(m, "adaptive") for m in MOUNT] + [("arm", "matched"), ("arm", "uniform")]


def measure(job):
    name, mount, mode = job
    f = fly_curve(
        name, mount, optimized=mode != "uniform", pace_from_off=mode == "matched", strict=False
    )
    s = f.stats
    keys = (
        "route_s",
        "total_s",
        "fuel_kg",
        "work_kJ",
        "curve_length_m",
        "curve_peak",
        "max_speed_m_s",
        "peak_supply_kN",
        "error_mm",
        "error_deg",
        "clipped",
        "arrived",
        "hold_position_m",
        "hold_velocity_m_s",
        "hold_error_deg",
        "hold_rate_deg_s",
        "joint_drift_deg",
    )
    row = dict(stance=name, mount=mount, schedule=mode, **{k: s[k] for k in keys})
    row["left_Ns"], row["right_Ns"] = s["side_impulse_Ns"]
    row["min_gate_m_s"] = min(s["gate_v"][1:-1])
    for i, t in enumerate(s["gate_s"][1:-1], 1):
        row[f"gate{i}_s"] = t
    row["passed"] = bool(
        s["arrived"]
        and not s["clipped"]
        and s["error_mm"] <= 0.1
        and s["error_deg"] <= 0.001
        and row["min_gate_m_s"] > 0.0
    )
    print(f"{name} {mount} {mode} {s['total_s']:.2f}s {s['fuel_kg']:.4f}kg {row['passed']}", flush=True)
    return row, np.r_[s["coeff"], s["gate_s"]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    jobs = [(name, m, mode) for name in STANCES for m, mode in CONFIGS]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = list(pool.map(measure, jobs))
    rows, clocks = zip(*results, strict=True)
    for name in STANCES:
        off = jobs.index((name, "off", "adaptive"))
        matched = jobs.index((name, "arm", "matched"))
        np.testing.assert_allclose(clocks[matched], clocks[off], rtol=1e-10, atol=1e-12)
    save_csv(OUT / "curves.csv", rows)
    print(sum(r["passed"] for r in rows), "passed of", len(rows))


if __name__ == "__main__":
    main()
