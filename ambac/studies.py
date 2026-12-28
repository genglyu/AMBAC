"""Numerical refinement, mass redistribution, and fresh policy test angles."""

import math
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import mujoco as mj
import numpy as np

from . import policy
from .cases import cases
from .dynamics import load_model
from .experiment import RESULTS, save_csv
from .simulate import simulate


def sensitivity(job):
    case, field, value = job
    station = case.rig == "platform"
    # Keep the same 15°-calibrated path for *every* mass configuration.
    # Slow all cases equally so saturation does not confound the comparison.
    p = replace(case.plan, duration=24.0)
    m = load_model(dt=p.duration / 4800, platform=station, **{field: value})
    r = simulate(m, p).validate()
    a = r.stats
    return dict(
        rig=case.rig,
        varied=field,
        value=value,
        mass_kg=a["mass_kg"],
        yaw_deg=a["yaw_deg"],
        peak_torque_Nm=a["peak_torque_Nm"],
        positive_work_J=a["positive_work_J"],
        com_drift_m=a["max_com_drift_m"],
    )


def imbalance(job):
    """Keep the same path but add inertia to the left arm alone."""
    case, extra = job
    p = replace(case.plan, duration=8.0)
    m = load_model(dt=p.duration / 3200)
    link = m.body("arm_l").id
    m.body_mass[link] *= 1 + extra
    m.body_inertia[link] *= 1 + extra
    mj.mj_setConst(m, mj.MjData(m))
    stats = simulate(m, p).validate().stats
    return dict(
        extra_fraction=extra,
        left_arm_kg=m.body_mass[link],
        yaw_deg=stats["yaw_deg"],
        pitch_deg=stats["pitch_deg"],
        roll_deg=stats["roll_deg"],
        peak_torque_Nm=stats["peak_torque_Nm"],
        terminal_rate_deg_s=stats["final_omega_deg_s"],
    )


def refinement(job):
    case, n = job
    c = replace(case, steps=n)
    r = c.run()
    a = r.stats
    return dict(
        case=c.plan.name,
        steps=n,
        dt_s=a["dt_s"],
        yaw_error_deg=abs(a["yaw_deg"] - c.target),
        terminal_speed_deg_s=a["final_omega_deg_s"],
        peak_H_residual_Nms=a["H_error_Nms"],
        peak_com_drift_m=a["max_com_drift_m"],
        energy_error_J=a["energy_error_J"],
    )


def benchmark(job):
    rig, angle = job
    platform = rig == "platform"
    hybrid = rig == "hybrid"
    m = load_model(platform=platform)
    poly = policy.proposal(angle, platform, hybrid=hybrid)
    raw = float(policy.evaluate(m, poly)[0])
    if hybrid:
        p = policy.assist(m, angle, poly, "test")
    else:
        p = policy.timed_plan(m, policy.calibrate(m, poly, angle), "test")
    m.opt.timestep = p.duration / 3200
    r = simulate(m, p).validate(angle)
    a = r.stats
    return dict(
        rig=rig,
        target_deg=angle,
        unassisted_prediction_deg=raw,
        full_sim_yaw_deg=a["yaw_deg"],
        error_deg=a["yaw_deg"] - angle,
        duration_s=p.duration,
        peak_torque_Nm=a["peak_torque_Nm"],
        peak_rate_deg_s=a["peak_rate_deg_s"],
        final_rate_deg_s=a["final_omega_deg_s"],
        clearance_m=a["min_clearance_m"],
        propellant_kg=a["propellant_kg"],
    )


def speed(job):
    case, torque, rate = job
    m = load_model(platform=case.rig == "platform", torque_limit=torque)
    poly = np.asarray(case.plan.controls).reshape(-1, 2)
    p = policy.timed_plan(m, poly, "speed", np.deg2rad(rate))
    m.opt.timestep = p.duration / 3200
    a = simulate(m, p, np.deg2rad(rate)).validate(15).stats
    return dict(
        rig=case.rig,
        cap_Nm=torque,
        cap_deg_s=rate,
        time_s=p.duration,
        yaw=a["yaw_deg"],
        rate_deg_s=a["peak_rate_deg_s"],
        power_W=a["peak_power_W"],
        peak_torque_Nm=a["peak_torque_Nm"],
        tip_acc_g=a["peak_tip_acc_g"],
    )


def main():
    table = {case.plan.name: case for case in cases()}
    output = RESULTS / "studies"
    output.mkdir(exist_ok=True, parents=True)
    rng = np.random.default_rng(1217)
    test = [
        (rig, float(np.round(angle, 4)))
        for rig in ("humanoid", "platform", "hybrid")
        for angle in rng.uniform(3, 15 if rig == "platform" else 20, size=12)
        * rng.choice([-1.0, 1.0], size=12)
    ]
    mass = [
        (table[name], field, value)
        for name, field, values in [
            ("limbs", "arm_factor", [0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0]),
            ("platform", "payload", [0, 1000, 2500, 5000, 7500, 10000, 15000]),
            ("platform", "bus_factor", [1.0, 2.0, 5.0, 10.0, 20.0]),
        ]
        for value in values
    ]
    refine = [
        (table[name], int(table[name].steps * k))
        for name in ("limbs", "platform", "hybrid", "turn")
        for k in (0.5, 1, 2)
    ]
    caps = [
        (table[name], torque, rate)
        for name in ("limbs", "platform")
        for torque, rate in [(1e5, 90), (1e6, 90), (1e7, 90), (1e6, 360), (1e7, 900)]
    ]
    unbalanced = [(table["limbs"], v) for v in (0.0, 0.02, 0.05, 0.1, 0.2)]
    with ProcessPoolExecutor(max_workers=5) as pool:
        for method, jobs in [
            (sensitivity, mass),
            (imbalance, unbalanced),
            (speed, caps),
            (benchmark, test),
            (refinement, refine),
        ]:
            rows = list(pool.map(method, jobs))
            assert all(math.isfinite(v) for r in rows for v in r.values() if isinstance(v, float))
            save_csv(output / (method.__name__ + ".csv"), rows)
            print(method.__name__, len(rows), "runs passed", flush=True)


if __name__ == "__main__":
    main()
