"""Sensitivity of measured self-impact impulses to the soft-contact law.

Use the high incoming rate on all seven pairs at three time constants and
three friction coefficients. Compare identical 80 ms windows at two step
sizes. The settling tail can extend beyond that window for a soft contact.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product

import numpy as np

from .build import write
from .contact_coast import release
from .contact_study import FOLDER, PAIRS, approach
from .mobility import table

LAWS = tuple(product((0.006, 0.012, 0.024), (0.0, 0.35, 0.7)))
WINDOW = 0.08


def run_case(args):
    (key, part), (constant, mu) = args
    job = approach(key, part, 28)
    job["options"]["contact_law"] = dict(time_constant_s=constant, friction=mu)
    row = dict(key=key, part=part, rate_deg_s=28, time_constant_s=constant, friction=mu)
    for resolution, prefix in ((1, ""), (2, "half_")):
        try:
            a = release(job, WINDOW, resolution=resolution)
            r = a.report
            c = r["contact"]
            if c["normal_Ns"] <= 0:
                raise AssertionError("No contact occurred")
            values = dict(
                step_s=r["step_s"],
                normal_Ns=c["normal_Ns"],
                depth_m=c["max_depth_m"],
                dissipated_J=-r["energy_change_J"],
                peak_point_N=c["peak_point_N"],
                spin_deg_s=float(np.linalg.norm(r["final_body_rate_deg_s"])),
                last_contact_s=c["episodes"][-1]["end_s"],
                stop_depth_deg=max(c["limit_depth_deg"], default=0.0),
                P_error_Ns=r["transfer"]["max_subtree_P_error_Ns"],
                H_error_Nms=r["transfer"]["max_subtree_H_error_Nms"],
                energy_error_J=r["energy_error_J"],
                passed=True,
                reason="",
            )
        except (ArithmeticError, ValueError) as e:
            values = dict(passed=False, reason=str(e)[:240])
        row.update({prefix + k: v for k, v in values.items()})
    if row["passed"] and row["half_passed"]:
        row["impulse_difference_pct"] = 100 * abs(row["normal_Ns"] / row["half_normal_Ns"] - 1)
    else:
        print(key, part, constant, mu, row["reason"], row["half_reason"], flush=True)
    return row


def run(workers=8):
    FOLDER.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(run_case, product(PAIRS, LAWS)))
    write(FOLDER / "sensitivity.json", rows)
    table(FOLDER / "sensitivity.csv", rows, keys=list(dict.fromkeys(k for row in rows for k in row)))
    print(sum(x["passed"] and x["half_passed"] for x in rows), "of", len(rows))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=8)
    run(**vars(cli.parse_args()))
