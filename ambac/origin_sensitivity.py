"""Vary inertial assumptions while retaining the same envelopes and joint limits."""

import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

from .continuation import Segment, Transfer
from .experiment import save_csv
from .flight import fly
from .origin import Layout, dexterous
from .origin_controls import DEST
from .origin_study import BASE, initial_state, record, write_json
from .spatial_export import orientation

OUT = DEST / "sensitivity"
TRIALS = {
    "nominal": {},
    "shield_low": dict(shield=1500.0),
    "shield_high": dict(shield=4500.0),
    "limbs_low": dict(limb_scale=0.80),
    "limbs_high": dict(limb_scale=1.20),
    "tool_low": dict(tool=750.0),
    "tool_high": dict(tool=2250.0),
    "pack_low": dict(pack=1800.0),
    "pack_high": dict(pack=5800.0),
    "shins_low": dict(leg_share=0.10),
    "shins_high": dict(leg_share=0.60),
    "all_low": dict(uniform_scale=0.80),
    "all_high": dict(uniform_scale=1.20),
    "offload": dict(gross=57000.0, shield=0.0),
}


def sensitivity(name):
    layout = Layout(**TRIALS[name])
    ref = json.loads((DEST / "plans" / "early.json").read_text())
    plan = Segment(**ref["plan"])
    # A common time extension isolates inertia effects and avoids clipping.
    p = replace(plan, duration=1.4 * plan.duration)
    r = fly(p, steps=2000, plant=dexterous(layout), check=False)
    r.validate(closed=False)
    s = r.stats
    task = Transfer(orientation(plan.goal), options=BASE, layout=layout)
    if s["attitude_error_deg"] < 1e-6:
        task.candidates.append(task.candidate(plan.keys, plan.direct, 1, 0.50, False))
    task.trial(seed_keys=plan.keys, n=20, iterations=70)
    task.trial(seed_keys=plan.keys, n=40, iterations=70)
    task.trial(amplitude=0.48)
    if not task.candidates:
        task.search()
    try:
        new = task.run(name, steps=2000, state=initial_state(task))
    except ValueError:
        task.search()
        new = task.run(name, steps=2000, state=initial_state(task))
    info = record(task, new)
    write_json(OUT / (name + ".json"), dict(fixed=s, adjusted=info))
    res = info["stats"]
    return dict(
        name=name,
        mass_kg=s["mass_kg"],
        fixed_time_s=p.duration,
        fixed_error_deg=s["attitude_error_deg"],
        fixed_work_J=s["positive_work_J"],
        fixed_peak_Nm=s["requested_torque_Nm"],
        fixed_peak_W=s["stage_peak_power_W"],
        adjusted_time_s=res["duration_s"],
        adjusted_error_deg=res["hold_error_deg"],
        adjusted_work_J=res["positive_work_J"],
        adjusted_peak_Nm=res["requested_torque_Nm"],
        adjusted_peak_W=res["stage_peak_power_W"],
        adjusted_gap_m=res["min_clearance_m"],
    )


def retime(job):
    f, t = job
    p = Segment(**json.loads(f.read_text())["plan"])
    if t is None:
        t = p.duration
    # Set the limits above all demands, so these runs measure requirements.
    r = fly(replace(p, duration=t), cap=1e10, rate=1e5, steps=2400, plant=dexterous())
    r.stats["cycles"] = p.cycles
    return dict(
        path=f.stem,
        **{
            key: r.stats[key]
            for key in (
                "duration_s",
                "cycles",
                "target_angle_deg",
                "requested_torque_Nm",
                "peak_rate_deg_s",
                "positive_work_J",
                "stage_peak_power_W",
                "peak_root_acc_g",
                "peak_tip_acc_g",
                "hold_error_deg",
                "hold_omega_deg_s",
            )
        },
    )


def armature(value):
    import mujoco as mj
    import numpy as np

    m = dexterous(armature=value)
    p = Segment(**json.loads((DEST / "plans" / "early.json").read_text())["plan"])
    d = mj.MjData(m)
    d.qpos[7:] = p.q0
    d.qpos[8] = np.pi / 2
    mj.mj_forward(m, d)
    M = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, M)
    if np.any(d.warning.number):
        raise AssertionError("Numerical warning at the aligned shoulder")
    # High limit for this diagnostic only. Mark overshoots of the base cap.
    s = fly(p, cap=1.0e6, plant=m, steps=2400).stats
    return dict(
        armature_kg_m2=value,
        aligned_min_eigenvalue=np.linalg.eigvalsh(M)[0],
        duration_s=p.duration,
        peak_Nm=s["requested_torque_Nm"],
        within_100kNm=bool(s["requested_torque_Nm"] <= 1.0e5),
        positive_work_J=s["positive_work_J"],
        hold_error_deg=s["hold_error_deg"],
    )


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    paths = [DEST / "plans" / "half_power.json", DEST / "extended" / "yaw180_power.json"]
    timings = [(f, t) for f in paths for t in (None, 5.0, 3.0, 1.5, 1.1)]
    with ProcessPoolExecutor(max_workers=14) as pool:
        rows = list(pool.map(sensitivity, TRIALS))
        fast = list(pool.map(retime, timings))
        drives = list(pool.map(armature, (1.0, 25.0, 250.0, 2500.0)))
    save_csv(OUT / "drives.csv", drives)
    save_csv(OUT / "mass.csv", rows)
    save_csv(OUT / "retime.csv", fast)
    for r in rows:
        print(r["name"], round(r["fixed_error_deg"], 5), round(r["adjusted_time_s"], 4))
    for r in fast:
        print(round(r["duration_s"], 3), round(r["stage_peak_power_W"] / 1e6, 3), "MW")


if __name__ == "__main__":
    main()
