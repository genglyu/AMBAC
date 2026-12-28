"""Restart from a measured state inside a collision, near peak compression.

Compare the free continuation with the uninterrupted 80 ms trial. Then switch
on feedback from that same sample and independently refine the recovery.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .build import write
from .condition import assemble
from .contact_coast import release
from .contact_study import FOLDER, PAIRS
from .controller import Request, Snapshot, record_state
from .feedback_flight import rollout
from .mobility import table

DESTINATION = FOLDER / "restart"


def one(pair):
    key, part = pair
    label = f"{key}_{part}_28"
    folder = DESTINATION / label
    folder.mkdir(exist_ok=True, parents=True)
    source = FOLDER / label
    job = json.loads((source / "input.json").read_text())
    with np.load(source / "passive" / "coast.npz") as z:
        # The depth channel is a running maximum over all preceding RK stages.
        # Take the first saved sample after that maximum has been reached.
        i = int(np.argmax(z["max_depth_m"]))
        t = float(z["t"][i])
        state = record_state(assemble(key, physical=True), z, i)
        job["state"] = state
        write(folder / "input.json", job)
        request = Request.parse(job)
        r = request.craft.vehicle()
        start = Snapshot.start(request, r)
        r.at(start.q, start.dq)
        depth = -float(min(contact.dist for contact in r.d.contact))
        if depth <= 1e-5:
            raise AssertionError("Expected a compressed pair")
        tail = release(job, float(z["t"][-1] - t))
        residual = {k: float(np.max(np.abs(tail.series[k] - z[k][i:]))) for k in ("qpos", "qvel", "H")}
        impulse = float(z["contact_Ns"][-1] - z["contact_Ns"][i])
        impulse_error = abs(tail.report["contact"]["normal_Ns"] - impulse)
        if max(residual["qpos"], residual["qvel"]) > 1e-6 or impulse_error > 1e-3:
            raise AssertionError(f"Restart changed free motion {residual}, {impulse_error}")
    row = dict(
        id=label,
        sample=i,
        time_s=t,
        depth_m=depth,
        remaining_normal_Ns=impulse,
        saved_pose_error=residual["qpos"],
        saved_rate_error=residual["qvel"],
        saved_H_error_Nms=residual["H"],
        remaining_impulse_error_Ns=impulse_error,
    )
    try:
        a = rollout(job)
        a.save(folder)
        b = rollout(job, resolution=2, cut_at=a.report["cutoff_s"])
        write(folder / "refined.json", b.report)
        for result in (a, b):
            for k in ("qpos", "qvel"):
                np.testing.assert_allclose(result.series[k][0], tail.series[k][0], atol=1e-10, rtol=0)
        row.update(
            passed=True,
            reason="",
            cutoff_s=a.report["cutoff_s"],
            fuel_kg=a.report["fuel_kg"],
            controlled_normal_Ns=a.report["contact"]["normal_Ns"],
            half_controlled_normal_Ns=b.report["contact"]["normal_Ns"],
            error_deg=a.report["target_error_deg"],
            half_error_deg=b.report["target_error_deg"],
            rated_speed_exceeded=a.report["rated_speed_exceeded"],
        )
    except (ArithmeticError, ValueError) as exc:
        row.update(passed=False, reason=str(exc)[:250])
    write(folder / "status.json", row)
    print(label, row["passed"], row["reason"], flush=True)
    return row


def run(workers=7):
    DESTINATION.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(one, PAIRS))
    write(DESTINATION / "summary.json", rows)
    table(DESTINATION / "summary.csv", rows, keys=list(dict.fromkeys(k for row in rows for k in row)))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=7)
    run(**vars(cli.parse_args()))
