"""Can the craft stop after self-impact with every jet disabled?

For each incoming shape and rate test two different measured hull rates.
The stationary hull carries non-zero total angular momentum through the
moving limbs. The counter-rotating hull cancels this momentum at t=0.
Only the latter case can stop all components with no external angular impulse.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy

import numpy as np

from .build import write
from .common import D2R
from .contact_study import CASES, FOLDER, approach
from .controller import NoSolution, measured_momentum
from .feedback import Feedback
from .feedback_flight import rollout
from .mobility import table

DESTINATION = FOLDER / "ambac"


def balanced(job):
    trial = deepcopy(job)
    trial.setdefault("options", {}).update(self_contact="allow", mode="ambac")
    ctrl = Feedback(trial)
    c = ctrl.req.craft
    mapping = np.asarray(c.info(ctrl.rig, c.q)["rate_map"])
    trial["state"]["omega_body_deg_s"] = (mapping @ c.dq / D2R).tolist()
    return trial


def one(args, *, root=DESTINATION):
    key, part, speed = args
    name = f"{key}_{part}_{speed}"
    folder = root / name
    folder.mkdir(exist_ok=True, parents=True)
    unbalanced = approach(*args)
    unbalanced["options"]["mode"] = "ambac"
    ctrl = Feedback(unbalanced)
    x = ctrl.start
    missing = measured_momentum(ctrl.rig, x)["total_norm_Nms"]
    try:
        ctrl.step(x.q, x.dq, x.R, x.w, x.v)
    except NoSolution as exc:
        if "angular momentum" not in str(exc):
            raise
    else:
        raise AssertionError("Failed to reject the non-zero H no-jet request")
    job = balanced(unbalanced)
    write(folder / "input.json", job)
    write(folder / "unbalanced.json", unbalanced)
    row = dict(
        id=name,
        key=key,
        part=part,
        rate_deg_s=speed,
        unbalanced_H_Nms=missing,
        counter_spin_deg_s=float(np.linalg.norm(job["state"]["omega_body_deg_s"])),
    )
    try:
        a = rollout(job)
        a.save(folder)
        r = a.report
        b = rollout(job, resolution=2, cut_at=r["cutoff_s"])
        write(folder / "refined.json", b.report)
        for trial in (a, b):
            s = trial.series
            if (
                s["u"].any()
                or s["integrals"][:, :6].any()
                or trial.report["fuel_kg"]
                or trial.report["contact"]["normal_Ns"] <= 0
            ):
                raise AssertionError("Expected self-contact with zero external load")
        z = a.series
        row.update(
            passed=True,
            reason="",
            initial_H_Nms=r["initial_momentum"]["total_norm_Nms"],
            normal_Ns=r["contact"]["normal_Ns"],
            half_normal_Ns=b.report["contact"]["normal_Ns"],
            cutoff_s=r["cutoff_s"],
            fuel_kg=r["fuel_kg"],
            initial_energy_kJ=float(z["energy"][0] / 1000),
            work_kJ=r["work_kJ"],
            motor_absorbed_kJ=float((z["integrals"][-1, 7] - z["integrals"][-1, 6]) / 1000),
            contact_loss_kJ=-r["contact"]["work_J"] / 1000,
            energy_error_J=r["energy_error_J"],
            rated_speed_exceeded=r["rated_speed_exceeded"],
            error_deg=r["target_error_deg"],
            half_error_deg=b.report["target_error_deg"],
            P_error_Ns=r["P_error_Ns"],
            H_error_Nms=r["H_error_Nms"],
            half_P_error_Ns=b.report["P_error_Ns"],
            half_H_error_Nms=b.report["H_error_Nms"],
        )
    except (ArithmeticError, ValueError) as exc:
        row.update(passed=False, reason=str(exc)[:240])
    write(folder / "status.json", row)
    print(name, row["passed"], row["reason"], flush=True)
    return row


def run(workers=8):
    DESTINATION.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(one, CASES))
    write(DESTINATION / "summary.json", rows)
    table(DESTINATION / "summary.csv", rows, keys=list(dict.fromkeys(k for row in rows for k in row)))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=8)
    run(**vars(cli.parse_args()))
