"""Separate the effects of uniform gravity, support and the available flight time.

Replays the two *bipedal* registered models. Attitude is never kinematically
imposed on the base. A floor is present only for the contact experiments.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..experiment import save_csv
from .common import D2R, G0
from .condition import assemble
from .flight import flight, norm
from .ms_comparison import ASSETS, TARGET, Slower, load_case
from .ms_trim import FLIGHT
from .surface import MOON, Jump, Transfer, run, xml
from .surface_study import summary

OUT = Path("results/film/gravity")
BIPEDS = ("rx78", "zaku")
STEPS = (0.0005, 0.00025, 0.000125)
REPORT = STEPS[1]


def model(key):
    if key not in BIPEDS:
        raise ValueError("Surface controls require two legs")
    name = key + FLIGHT[key][0]
    return name, assemble(name).plant.xml


def uniform(key, resolution=12):
    """Same actuator law at all three g's. Use a ballistically falling frame
    for the translation residual and a fixed inertial frame for rotations.
    """
    model(key)
    _, ch, c = load_case(ASSETS, key, None)
    assert c.passive
    r = c.rig
    grav = r.m.opt.gravity.copy()
    rows = []
    try:
        for g in (0.0, MOON, G0):
            r.m.opt.gravity[:] = [0.0, 0.0, -g]
            z, out = flight(
                r, Slower(c), c.T, resolution=resolution, passive=True, settle=0, preload=ch.x.load
            )
            t = z["t"]
            i = int(np.searchsorted(t, c.T - 1.0e-8))
            expected = z["com"][0] + t[:, None] * z["velocity"][0] - 0.5 * (t**2)[:, None] * [0, 0, g]
            V = z["velocity"][0] - t[:, None] * [0, 0, g]
            rot = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
            if not rows:
                base, tau, joints = rot, z["tau"], z["qpos"][:, 7:]
            row = dict(
                vehicle=key,
                gravity_m_s2=g,
                time_s=c.T,
                coast_s=out["drift_s"],
                dt_s=t[1],
                drop_m=float(z["com"][0, 2] - z["com"][i, 2]),
                peak_difference_deg=float((base.inv() * rot).magnitude().max() / D2R),
                peak_joint_difference_deg=float(np.abs(z["qpos"][:, 7:] - joints).max() / D2R),
                peak_motor_difference_Nm=float(np.abs(z["tau"] - tau).max()),
                ballistic_error_m=float(norm(z["com"] - expected).max()),
                linear_residual_Ns=float(r.mass * norm(z["velocity"] - V).max()),
                H_residual_Nms=out["H_error_Nms"],
                hold_deg=float((TARGET.inv() * rot[i:]).magnitude().max() / D2R),
                hold_rate_deg_s=out["hold_rate_deg_s"],
                load=out["torque_frac"],
                work_kJ=out["work_kJ"],
                fuel_kg=out["fuel_kg"],
            )
            if not (
                row["peak_difference_deg"] < 1.0e-7
                and row["peak_joint_difference_deg"] < 1.0e-7
                and row["ballistic_error_m"] < 1.0e-6
                and max(row["linear_residual_Ns"], row["H_residual_Nms"]) < 0.002
                and max(row["hold_deg"], row["hold_rate_deg_s"]) < 0.001
                and row["fuel_kg"] == 0.0
            ):
                raise ArithmeticError(row)
            rows.append(row)
    finally:
        r.m.opt.gravity[:] = grav
    return rows


@dataclass(frozen=True)
class Case:
    spec: Jump | Transfer
    pressure_x: float = 0.0
    yaw_bias: float = 0.0


def cases(key):
    model(key)
    # The reference specifies a vertical launch speed, not the realised
    # ballistic time. The latter is measured between two contact events.
    moon = Jump(yaw=10.0)
    pressure = -0.34 if key == "rx78" else 0.0
    hop = Jump(
        g=G0,
        dip=1.8,
        deep_knee=46,
        toe_knee=38,
        drive=0.31248,
        v=1.0,
        extend=0.075,
        delay_air=0.08,
    )
    return {
        "lunar": Case(moon, yaw_bias=0.0 if key == "rx78" else -0.342),
        "moon_stance": Case(Transfer()),
        "earth_stance": Case(Transfer(g=G0, swing=1.86, tilt=2.45), pressure),
        "earth": Case(hop, pressure),
        # Controls keep the same ratings and validation rules as the selected motions.
        "transfer_slow": Case(Transfer(g=G0)),
        **(
            {"centre": Case(Transfer(g=G0, swing=1.86, tilt=2.45))}
            if key == "rx78"
            else {"no_trim": Case(moon)}
        ),
        "deep": Case(
            replace(hop, deep_knee=65, toe_knee=52, drive=0.49, v=1.54, extend=0.095, delay_air=0.055)
        ),
    }


def ground(params):
    key, tag, step, out = params
    name, source = model(key)
    case = cases(key)[tag]
    spec = case.spec
    c = assemble(name)
    m = c.vehicle("native").m
    z, peak = run(spec, step, source=source, pressure_x=case.pressure_x, yaw_bias=case.yaw_bias)
    row = summary(tag, spec, z, peak, craft=c)
    rating = m.actuator_ctrlrange[:, 1]
    names = [m.joint(j).name for j in m.actuator_trnid[:, 0]]
    limits = {
        a: dict(
            rating_Nm=b,
            peak_ratio=d,
            peak_command_Nm=d * b,
            peak_applied_Nm=float(np.max(abs(z["tau"][:, i]))),
        )
        for i, (a, b, d) in enumerate(zip(names, rating, peak, strict=True))
    }
    row.update(
        vehicle=key,
        plant=name,
        pressure_x_m=case.pressure_x,
        yaw_bias_deg=case.yaw_bias,
        limiter=names[int(peak.argmax())],
        motors=limits,
        mass_kg=float(m.body_mass.sum()),
        knee_range_deg=(np.array([np.min(z["qpos"][:, 18]), np.max(z["qpos"][:, 18])]) / D2R).tolist(),
        gravity_m_s2=spec.g,
        max_support_share=min(row["share_left"][1], 1 - row["share_left"][0])
        if isinstance(spec, Transfer)
        else None,
    )
    if tag == "lunar":
        # Exact retiming of the nominal Moon action into 2v/g0. This
        # necessary speed check alone can reject it before torque allocation.
        free = (z["t"] >= spec.launch) & (z["t"] < spec.land)
        speed = c.vehicle("native").speed
        rate = np.abs(z["dq_cmd"][free]).max(axis=0) / speed
        row.update(
            retimed_air_s=2.0 * spec.v / G0,
            retimed_limiter=names[int(rate.argmax())],
            retimed_rate_frac=float(rate.max() * G0 / spec.g),
        )
    if step == REPORT and tag in ("lunar", "moon_stance", "earth_stance", "earth"):
        np.savez_compressed(out / f"{key}_{tag}.npz", **z)
        (out / f"{key}_{tag}.xml").write_text(xml(spec.g, spec.mu, step, source=source))
    print(
        key,
        tag,
        step,
        row["passed"],
        row["limiter"],
        round(row["torque_fraction"], 4),
        round(row.get("air_s", 0), 4),
        round(row["hold_deg"], 5),
        flush=True,
    )
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, default=OUT)
    p.add_argument("--workers", type=int, default=8)
    args = p.parse_args()
    dest = args.out
    dest.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(args.workers) as pool:
        flying = list(pool.map(uniform, BIPEDS))
        save_csv(dest / "freefall.csv", [row for rows in flying for row in rows])
        tasks = [(k, tag, step, dest) for step in STEPS for k in BIPEDS for tag in cases(k)]
        rows = list(pool.map(ground, tasks))
    (dest / "contact.json").write_text(json.dumps(rows, allow_nan=False, indent=2) + "\n")
    keys = "vehicle id gravity_m_s2 step_s passed pressure_x_m yaw_bias_deg limiter torque_fraction speed_fraction work_kJ peak_normal_kN peak_weight min_cop_margin_m max_support_share air_s rise_m turn_in_air_deg turn_ground_deg peak_landing_kN hold_deg hold_rate_deg_s hold_speed_m_s".split()
    save_csv(dest / "contact.csv", [{k: r.get(k) for k in keys} for r in rows])
    if not all(
        r["passed"]
        for r in rows
        if r["id"] in ("lunar", "moon_stance", "earth_stance", "earth") and r["step_s"] <= REPORT
    ):
        raise ArithmeticError("A selected contact experiment failed at a fine step")


if __name__ == "__main__":
    main()
