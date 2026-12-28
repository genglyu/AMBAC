"""Unpowered joints, with and without an explicitly modelled viscous brake."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial

import numpy as np

from .build import write
from .common import D2R
from .condition import assemble
from .design_data import ORDER
from .feedback_flight import rollout
from .mobility import table
from .recovery import OUT
from .state_study import hit

FOLDER = OUT / "passive"
JOINTS = [(k, "elbow_l") for k in ORDER] + [
    ("rx78", "knee_l"),
    ("zaku", "knee_l"),
    ("oggo", "drum_pitch_l"),
]
TIMEOUT = 48.0


def example(key, name, brake):
    c = assemble(key)
    r = c.vehicle()
    r.at(c.q)
    i = list(c.joints).index(name) + 6
    # Effective hinge inertia at the initial shape with other joints held
    # and an unactuated base. Time constant is a hypothesis, not a rating.
    inertia = r.M[i, i] - r.M[i, :6] @ np.linalg.solve(r.M[:6, :6], r.M[:6, i])
    job = hit(key, "intact")
    job["state"]["joints"] = {
        name: dict(state="passive", rate_deg_s=12, damping_Nm_s=float(inertia / 0.4) if brake else 0.0)
    }
    job["options"] = dict(self_contact="allow", emergency=True)
    return job


def flight(args, *, root=FOLDER, supply="rcs"):
    key, name, label = args
    job = example(key, name, label == "damped")
    if label in ("coast", "momentum"):
        job["options"]["passive_policy"] = label
    if supply != "rcs":
        job["options"]["supply"] = supply
    tag = key + "_" + name + "_" + label
    folder = root / tag
    folder.mkdir(exist_ok=True, parents=True)
    write(folder / "input.json", job)
    i = list(assemble(key).joints).index(name)
    row = dict(
        key=key,
        joint=name,
        mode=label,
        id=tag,
        damping_Nm_s=job["state"]["joints"][name]["damping_Nm_s"],
    )
    cutoff = None
    for resolution, prefix in ((1, ""), (2, "half_")):
        obs = []

        def trace(t, d, v, err, obs=obs):
            obs.append(
                (
                    t,
                    err,
                    np.linalg.norm(v),
                    np.linalg.norm(d.qvel[3:6]) / D2R,
                    d.qpos[7 + i] / D2R,
                    d.qvel[6 + i] / D2R,
                    np.max(abs(d.qvel[6:])) / D2R,
                    float(d.ctrl[i]),
                )
            )

        try:
            sim = rollout(job, trace=trace, resolution=resolution, timeout=TIMEOUT, cut_at=cutoff)
            r = sim.report
            cutoff = r["cutoff_s"]
            if resolution == 1:
                sim.save(folder)
            else:
                write(folder / "refined.json", r)
            if r["passive_joints"] != [name] or np.any(sim.series["tau"][:, i]):
                raise AssertionError("Passive bearing received motor power")
            obs_result = {
                k: r[k]
                for k in (
                    "cutoff_s",
                    "fuel_kg",
                    "work_kJ",
                    "bearing_work_J",
                    "torque_frac",
                    "speed_frac",
                    "target_error_deg",
                    "hold_rate_deg_s",
                    "hold_speed_m_s",
                    "P_error_Ns",
                    "H_error_Nms",
                    "energy_error_J",
                )
            }
            obs_result.update(
                passed=True,
                reason="",
                normal_Ns=r["contact"]["normal_Ns"],
                margin=r["min_margin"],
                stop_Nms=float(np.linalg.norm(r["contact"]["limit_impulse_Nms"])),
                stop_work_J=r["contact"]["limit_work_J"],
                stop_depth_deg=max(r["contact"]["limit_depth_deg"], default=0.0),
            )
        except (ArithmeticError, ValueError) as exc:
            obs_result = dict(passed=False, reason=str(exc)[:190])
        arr = np.array(obs)
        if len(arr) == 0 or np.any(arr[:, -1]):
            raise AssertionError("Missing observation or powered hinge")
        np.savetxt(
            folder / (prefix + "trace.csv"),
            arr,
            delimiter=",",
            comments="",
            header="time_s,error_deg,speed_m_s,spin_deg_s,hinge_deg,hinge_rate_deg_s,max_rate_deg_s,hinge_motor_Nm",
        )
        obs_result.update(
            last_s=float(arr[-1, 0]),
            last_error_deg=float(arr[-1, 1]),
            last_rate_deg_s=float(arr[-1, 5]),
            max_motor_Nm=float(abs(arr[:, -1]).max()),
        )
        row.update({prefix + k: v for k, v in obs_result.items()})
    write(folder / "status.json", row)
    print(tag, row["passed"], row["half_passed"], row["reason"], flush=True)
    return row


def run(workers=8, cohort="original"):
    dest = FOLDER
    labels = ("free", "damped", "coast")
    supply = "rcs"
    joints = JOINTS
    if cohort == "momentum":
        dest = FOLDER / "momentum"
        labels = ("momentum",)
    elif cohort == "ms":
        dest = OUT.parent / "ms" / "passive"
        labels = (*labels, "momentum")
        joints = [(k + "_ms", n) for k, n in JOINTS]
        supply = "native"
    dest.mkdir(exist_ok=True, parents=True)
    jobs = [(k, n, b) for k, n in joints for b in labels]
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(partial(flight, root=dest, supply=supply), jobs))
    write(dest / "summary.json", rows)
    table(dest / "summary.csv", rows, keys=list(dict.fromkeys(k for row in rows for k in row)))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=8)
    cli.add_argument("--cohort", choices=("original", "ms", "momentum"), default="original")
    run(**vars(cli.parse_args()))
