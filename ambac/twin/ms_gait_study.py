"""Reproducible gait tests. Count actual single-support intervals, not commands."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..experiment import save_csv
from .common import D2R
from .condition import assemble
from .flight import norm
from .ms_gravity import BIPEDS, model
from .ms_walk import Gait, Hardware, forward, plant, reference
from .surface import MOON, sole_geometry
from .surface_study import contiguous, sole_margins

OUT = Path("results/film/steps")
STEPS = (0.001, 0.0005)
TASKS = ("straight", "arc", "pivot")
BASE = Hardware()
MID = Hardware(4.0, 2.0)
HIGH = Hardware(16.0, 4.0)


def cases(task):
    heading, distance = {"straight": (0.0, 1.3), "arc": (24.0, 1.3), "pivot": (30.0, 0.0)}[task]
    s = Gait(
        gap=0.4,
        push_x=0.49,
        push_y=0.39,
        arm=0.18,
        width=0.1,
        depth=0.36,
        lift=0.34,
        swing=1.47,
        transfer=0.60,
        yaw=heading,
        stride=distance,
        padding=7.0,
    )
    change = {
        "straight": dict(
            depth=0.296,
            gap=0.267,
            arm=0.139,
            width=0.167,
            lean=0.032,
            sway=0.276,
            push_x=0.506,
            push_y=0.334,
            transfer=0.574,
            swing=1.741,
        ),
        "arc": dict(
            depth=0.300,
            gap=0.464,
            arm=0.100,
            width=0.132,
            lean=0.028,
            sway=0.369,
            push_x=0.529,
            push_y=0.261,
            transfer=0.580,
            swing=1.939,
        ),
        "pivot": dict(
            depth=0.30,
            gap=0.30,
            arm=0.12,
            width=0.20,
            lean=0.062,
            sway=0.294,
            push_x=0.515,
            push_y=0.335,
            transfer=0.78,
            swing=1.93,
        ),
    }
    fast = replace(s, swing=0.86, transfer=0.41)
    return {
        "moon": (replace(s, swing=2.6, transfer=1.04, g=MOON, padding=14.0, gap=0.51), BASE),
        "common": (s, BASE),
        "tuned": (replace(s, padding=14.0, **change[task]), BASE),
        "fast_stock": (fast, BASE),
        "fast": (fast, MID),
        "sprint": (replace(s, swing=0.69, transfer=0.30), HIGH),
    }


def evaluate(key, task, setup, s, hw, m, v, z, r):
    t = z["t"]
    dt = t[1]
    q = z["qpos"]
    omega = z["qvel"][:, 6:]
    B = Rotation.from_quat(q[:, 3:7], scalar_first=True)
    target = Rotation.from_euler("z", s.yaw, degrees=True)
    hold = t > t[-1] - 0.5
    settle = (target.inv() * B[hold]).magnitude().max() / D2R
    rate = norm(z["qvel"][hold, 3:6]).max() / D2R
    speed = norm(z["velocity"][hold]).max()
    err = norm(z["com"][-1, :2] - r["com"][-1, :2])
    cap = m.actuator_ctrlrange[:, 1]
    util = abs(z["request"]).max(axis=0) / cap
    effort = abs(z["tau"]).max(axis=0) / cap
    velocity = abs(omega).max(axis=0) / v
    margin = np.minimum(q[:, 7:] - m.jnt_range[1:, 0], m.jnt_range[1:, 1] - q[:, 7:]).min() / D2R
    audit = assemble(model(key)[0]).audit(q[:, 7:], False)
    f = z["force"]
    N = f[:, :, 2]
    mg = m.body_mass.sum() * s.g
    loaded = N > 0.03 * mg
    squeeze = norm(np.diff(z["feet"][:, :, :2], axis=0))
    drift = (squeeze * (loaded[1:] & loaded[:-1])).sum(axis=0)
    sole = sole_geometry(m)[1]
    support = sole_margins(z["feet"], z["soles"], z["cop"][:, None, :2], sole)[:, 0]
    # Single support uses only the *loaded* foot's projected polygon.
    for side in [0, 1]:
        use = np.flatnonzero(loaded[:, side] & ~loaded[:, 1 - side])
        if len(use):
            basis = z["soles"][use, side, :2, :2]
            local = np.linalg.solve(basis, (z["cop"][use, :2] - z["feet"][use, side, :2])[..., None])[
                ..., 0
            ]
            # Include the split below 3% BW in the 'double' metric if both
            # feet still exert a nonzero force.
            single = use[N[use, 1 - side] < 1.0]
            support[single] = np.min(sole - abs(local[N[use, 1 - side] < 1.0]), axis=1)
    count = []
    for leg, a, b, *_ in r["steps"]:
        k = int(leg)
        off = (t >= a) & (t <= b) & (N[:, k] < 1.0) & (N[:, 1 - k] > 0.35 * mg)
        gaps = contiguous(off)
        if len(gaps):
            i, j = max(gaps, key=lambda v: v[1] - v[0])
            count.append(
                dict(
                    side="lr"[k],
                    lift=t[i],
                    touch=t[j],
                    single_s=t[j] - t[i],
                    clearance_m=z["lowest"][i:j, k].max(),
                )
            )
    # Mechanical work uses the applied, clipped motor values.
    positive = np.maximum(z["tau"][:-1] * np.diff(q[:, 7:], axis=0), 0.0).sum(1)
    R = z["velocity"] - z["velocity"][0]
    dP = (f.sum(1) - [0.0, 0.0, mg])[:-1].cumsum(0) * dt - m.body_mass.sum() * R[1:]
    dH = z["moment"][:-1].cumsum(0) * dt - (z["H"][1:] - z["H"][0])
    balance = (
        len(count) == s.steps
        and all(x["single_s"] > s.swing * 0.60 and x["clearance_m"] > 0.75 * s.lift for x in count)
        and max(drift) < 0.04
        and N[t >= 0.3].sum(axis=1).min() > 0.30 * mg
        and support[t >= 0.3].min() > -0.001
        and settle < 0.15
        and speed < 0.015
        and rate < 0.12
        and err < 0.08
    )
    limit = util.max() < 1 and velocity.max() < 1 and margin > 0.0
    return dict(
        vehicle=key,
        task=task,
        case=setup,
        step_s=dt,
        passed=bool(balance and limit and audit["passed"]),
        balanced=bool(balance),
        within_ratings=bool(limit),
        clearance=audit["passed"],
        torque_x=hw.torque,
        speed_x=hw.speed,
        gravity=s.g,
        actions=len(count),
        command_window_s=s.active,
        elapsed_s=t[-1],
        displacement_m=norm(z["com"][-1, :2] - z["com"][0, :2]),
        peak_speed_m_s=norm(z["velocity"][:, :2]).max(),
        final_yaw_deg=B[-1].as_euler("ZYX", degrees=True)[0],
        hold_deg=settle,
        hold_rate_deg_s=rate,
        hold_speed_m_s=speed,
        final_com_error_m=err,
        foot_travel_m=drift.max(),
        min_cop_margin_m=support[t >= 0.3].min(),
        min_joint_margin_deg=margin,
        max_friction=(norm(f[:, :, :2][loaded]) / N[loaded]).max(),
        peak_normal_kN=N.sum(axis=1).max() * 0.001,
        demand=util.max(),
        utilization=effort.max(),
        limiter=m.joint(int(util.argmax()) + 1).name,
        max_speed_fraction=velocity.max(),
        peak_positive_kW=positive.max() * 0.001 / dt,
        work_kJ=positive.sum() * 0.001,
        fuel_kg=0.0,
        P_residual_Ns=norm(dP).max(),
        H_residual_Nms=norm(dH).max(),
        active_start_s=s.padding,
        first_lift_s=count[0]["lift"] if count else None,
        last_touch_s=count[-1]["touch"] if count else None,
        footfalls=count,
        settings=asdict(s),
        audit=audit,
        pressure_residual_m=r["residual"].max(),
    )


def test_case(item):
    k, task, setup, dt, out = item
    s, hw = cases(task)[setup]
    m, v = plant(k, s, hw, dt)
    r = reference(m, s)
    z = forward(m, r, np.arange(round(s.total / dt) + 1) * dt)
    row = evaluate(k, task, setup, s, hw, m, v, z, r)
    print(
        k,
        task,
        setup,
        dt,
        row["passed"],
        row["balanced"],
        row["within_ratings"],
        row["clearance"],
        *(
            round(row[a], 4)
            for a in (
                "demand",
                "hold_deg",
                "max_speed_fraction",
                "foot_travel_m",
                "min_joint_margin_deg",
                "min_cop_margin_m",
                "peak_positive_kW",
            )
        ),
        flush=True,
    )
    if row["passed"] and dt == STEPS[-1]:
        np.savez_compressed(
            out / f"{k}_{task}_{setup}.npz",
            **{
                a: z[a]
                for a in (
                    "qpos",
                    "qvel",
                    "com",
                    "velocity",
                    "t",
                    "force",
                    "lowest",
                    "feet",
                    "cop",
                    "tau",
                )
            },
        )
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=9)
    p.add_argument("--out", type=Path, default=OUT)
    p.add_argument("--scan", action="store_true")
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    steps = STEPS[:1] if a.scan else STEPS
    with ProcessPoolExecutor(a.workers) as pool:
        tasks = [
            (k, task, setup, dt, a.out)
            for dt in steps
            for task in TASKS
            for setup in cases(task)
            for k in BIPEDS
        ]
        rows = list(pool.map(test_case, tasks))
        if not a.scan:
            fine = list(
                pool.map(
                    test_case,
                    [
                        (k, task, setup, STEPS[-1] * 0.5, a.out)
                        for k in BIPEDS
                        for task in TASKS
                        for setup in ("tuned", "moon", "fast", "common", "sprint")
                    ],
                )
            )
            (a.out / "gait-refined.json").write_text(json.dumps(fine, allow_nan=False, indent=2) + "\n")
    (a.out / "gait.json").write_text(json.dumps(rows, allow_nan=False, indent=2) + "\n")
    save_csv(
        a.out / "gait.csv",
        [{k: v for k, v in r.items() if not isinstance(v, (dict, list))} for r in rows],
    )


if __name__ == "__main__":
    main()
