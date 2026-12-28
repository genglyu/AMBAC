"""Retiming experiments with assumed high-performance actuators.

Terrain: raise launch speed with sqrt(g), leave the physical contact law
alone. Space: replay identical joint shapes with an unpowered 2 s coast.
The serialized strength assumptions multiply each actuator's own limit.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..experiment import save_csv
from .common import D2R, G0
from .condition import assemble
from .design_data import ORDER
from .flight import flight
from .ms_comparison import ASSETS, TARGET, Slower, load_case
from .ms_gravity import BIPEDS, cases, model
from .surface import MOON, run
from .surface_study import summary

OUT = Path("results/film/power")


def free(arg):
    k, scale = arg
    req, ch, c = load_case(ASSETS, k, None)
    from copy import copy

    r = copy(c.rig)
    r.m = copy(r.m)
    hw = scale**2
    r.effort = r.effort * hw
    r.m.actuator_ctrlrange[:] *= hw
    r.speed = r.speed * scale
    total = c.T / scale
    resolution = c.res * 2 * scale
    assert c.passive
    diag = {}
    # All phases retain the same number of RK4 stages as the base experiment.
    z, s = flight(
        r,
        Slower(c),
        total,
        period=0.01,
        resolution=resolution,
        settle=0.0,
        passive=True,
        preload=ch.x.load,
        diagnostics=diag,
    )
    i = np.searchsorted(z["t"], total - 1.0e-8)
    hold = Rotation.from_quat(z["qpos"][i:, 3:7], scalar_first=True)
    error = float((TARGET.inv() * hold).magnitude().max() / D2R)
    peak = diag["motor_peak_Nm"]
    j = (peak / r.effort).argmax()
    if (
        not s["hold_pass"]
        or error > 0.001
        or s["reserve"] < 0.01 - 1.0e-6
        or s["fuel_kg"] != 0.0
        or max(s["P_error_Ns"], s["H_error_Nms"]) > 0.002
        or not req.craft.audit(z["qpos"][:, 7:], False)["passed"]
    ):
        raise ArithmeticError((k, scale, error, s["H_error_Nms"], s["hold_rate_deg_s"]))
    result = dict(
        vehicle=k,
        torque_x=hw,
        speed_x=scale,
        duration_s=total,
        dt_s=s["step_s"],
        work_kJ=s["work_kJ"],
        peak_power_kW=s["peak_power_kW"],
        torque_fraction=s["torque_frac"],
        speed_fraction=s["speed_frac"],
        limiter=r.m.joint(int(j) + 1).name,
        peak_Nm=peak[j],
        rating_Nm=r.effort[j],
        hold_error_deg=error,
        hold_rate_deg_s=s["hold_rate_deg_s"],
        fuel_kg=s["fuel_kg"],
        P_error_Ns=s["P_error_Ns"],
        H_error_Nms=s["H_error_Nms"],
    )
    print(k, scale, total, round(result["peak_power_kW"], 3), flush=True)
    return result


def retime(s):
    a = np.sqrt(G0 / MOON)
    return replace(
        s,
        g=G0,
        v=s.v * a,
        dip=s.dip / a,
        delay=s.delay / a,
        drive=s.drive / a,
        extend=s.extend / a,
        delay_air=s.delay_air / a,
        support_vel=s.support_vel / a,
        support_momentum=s.support_momentum * a,
    )


def jump(arg):
    key, sv, dt, folder = arg
    name, path = model(key)
    craft = assemble(name)
    case = cases(key)["lunar"]
    s = retime(case.spec)
    z, peak = run(s, dt, source=path, yaw_bias=case.yaw_bias, motor_scale=16.0, servo_rate=sv)
    row = summary("high_jump", s, z, peak, craft=craft, speed_scale=4.0)
    rig = craft.vehicle("native")
    row.update(
        vehicle=key,
        torque_x=16,
        speed_x=4,
        servo_x=sv,
        yaw_bias_deg=case.yaw_bias,
        limiter=rig.m.joint(int(peak.argmax()) + 1).name,
        peak_command_Nm=float((rig.effort * peak * 16).max()),
    )
    if sv > 1 and dt == 0.0001:
        np.savez_compressed(folder / (key + "_high_jump.npz"), **z)
    print("1g", key, sv, dt, row["passed"], round(row["turn_in_air_deg"], 4), flush=True)
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--out", type=Path, default=OUT)
    p.add_argument("--mode", choices=("free", "jump", "both"), default="both")
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(a.workers) as pool:
        if a.mode != "free":
            rows = list(
                pool.map(
                    jump,
                    [
                        (k, sv, dt, a.out)
                        for sv in (np.sqrt(G0 / MOON), 1.0)
                        for dt in (0.0001, 0.00005)
                        for k in BIPEDS
                    ],
                )
            )
            (a.out / "jump.json").write_text(json.dumps(rows, allow_nan=False, indent=2) + "\n")
            if not all(r["passed"] for r in rows if r["servo_x"] > 1):
                raise ArithmeticError("Faster airborne controller failed")
        if a.mode != "jump":
            rows = list(pool.map(free, [(k, scale) for k in reversed(ORDER) for scale in (1, 2, 4)]))
            save_csv(a.out / "free.csv", rows)


if __name__ == "__main__":
    main()
