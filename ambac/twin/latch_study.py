"""Compare pure AMBAC and jet feedback from the same mid-slew latch.

Uses the five post-latch measurements and powered results of impact_study.
No motor is commanded on a locked axis and no tank is used on the AMBAC leg.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .build import write
from .controller import solve
from .design_data import ORDER
from .impact_study import FOLDER as EVENTS
from .mobility import table
from .recovery import OUT

FOLDER = OUT / "latch"


def one(key):
    source = EVENTS / (key + "_locked")
    transition = json.loads((source / "event.json").read_text())
    powered = json.loads((source / "feedback.json").read_text())
    folder = FOLDER / key
    folder.mkdir(exist_ok=True, parents=True)
    job = dict(
        state=transition["state"],
        goal=powered["request"]["goal"],
        options=dict(mode="ambac", self_contact="allow", bounds=dict(fuel_kg=0)),
    )
    write(folder / "input.json", job)
    row = dict(
        key=key,
        initial_H_Nms=float(np.linalg.norm(transition["after_H_about_own_com_Nms"])),
        spin_deg_s=float(np.linalg.norm(job["state"]["omega_body_deg_s"])),
        latch_loss_kJ=transition["latch_loss_J"] / 1000,
        powered_time_s=powered["cutoff_s"],
        powered_fuel_kg=powered["fuel_kg"],
        powered_work_kJ=powered["work_kJ"],
        powered_contact_Ns=powered["contact"]["normal_Ns"],
    )
    try:
        result = solve(job)
        result.save(folder)
        a, b = result.report["chosen"], result.report["refined"]
        if result.trajectory["u"].any() or a["fuel_kg"] or b["fuel_kg"]:
            raise AssertionError("Powered a purportedly unpowered manoeuvre")
        with np.load(source / "flight.npz") as z:
            for channel in ("qpos", "qvel", "H", "velocity", "com"):
                np.testing.assert_allclose(
                    result.trajectory[channel][0], z[channel][0], rtol=1e-10, atol=1e-7
                )
        row.update(
            passed=True,
            reason="",
            mode=a["name"],
            time_s=a["time_s"],
            work_kJ=a["work_kJ"],
            fuel_kg=a["fuel_kg"],
            margin=a["min_margin"],
            target_error_deg=a["target_error_deg"],
            half_error_deg=b["target_error_deg"],
            normal_Ns=a["collision_impulse_Ns"],
            peak_torque=a["peak_torque"],
            peak_rate=a["peak_rate"],
            max_P_error_Ns=a["max_P_error_Ns"],
            max_H_error_Nms=a["max_H_error_Nms"],
        )
    except (ArithmeticError, ValueError) as exc:
        row.update(passed=False, reason=str(exc)[:300])
    write(folder / "status.json", row)
    print(key, row["passed"], row.get("time_s"), row["reason"], flush=True)
    return row


def run(workers=5):
    FOLDER.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(one, ORDER))
    write(FOLDER / "summary.json", rows)
    table(FOLDER / "summary.csv", rows, keys=list(dict.fromkeys(k for row in rows for k in row)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=5)
    run(**vars(parser.parse_args()))
