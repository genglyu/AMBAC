"""Clear a 30 m gate with the saber settled before arrival.

The unregistered numerical controls isolate pull duration, swing duration
and left-arm timing. Only an audited pair of integrations enters playback.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .build import write
from .flight import PERIOD
from .ms_draw import hardware, run
from .ms_inputs import UNPACKED
from .ms_powered import OUT as POWERED
from .ms_powered import case, control_trial, quick, simulate
from .state_study import write_rows

OUT = POWERED.parent / "quick"


def rate_checks(folder):
    """Recompute one factor at a time, without reading any mesh or saved flight."""
    fast = quick()
    variants = {
        "original": case(),
        "pull_only": replace(case(), pull_s=fast.pull_s),
        "compressed": replace(fast, arm_ramp_s=0.0),
        "quick": fast,
    }
    rows = []
    with TemporaryDirectory() as tmp:
        h = hardware(Path(tmp))
        rig = h[1][2]
        for name, move in variants.items():
            for dt in (0.002, 0.001):
                z, r, _ = simulate(h, move, dt)
                after = slice(round(move.handoff / dt), round(r["overlap"]["trim_s"] / dt) + 1)
                rates = np.abs(z["qvel"][after, 6:12])
                frac = rates / rig.speed[:6]
                i, j = np.unravel_index(np.argmax(frac), frac.shape)
                margin = r["t30_s"] - r["overlap"]["trim_s"]
                rows.append(
                    dict(
                        name=name,
                        dt_s=dt,
                        pull_s=move.pull_s,
                        turn_s=move.turn_s,
                        arm_ramp_s=move.arm_ramp_s,
                        joint=rig.table[j].name,
                        speed_deg_s=np.rad2deg(rates[i, j]),
                        limit_deg_s=np.rad2deg(rig.speed[j]),
                        swing_ratio=frac[i, j],
                        all_joints_ratio=r["peak_joint_rate_ratio"],
                        numerical_pass=r["numerical_pass"],
                        mesh_checked=False,
                        ready_margin_s=margin if r["numerical_pass"] else None,
                        ready_in_time=bool(r["numerical_pass"] and margin >= 0),
                    )
                )
    folder.mkdir(parents=True, exist_ok=True)
    write_rows("rates", rows, folder)
    return rows


def hip_control(folder, source):
    """Tucking the foot moves it away from the plate but into the left plume."""
    move = replace(quick(), hip_limit_deg=10.5)
    _, attempts = control_trial(("hip10_5", move, source))
    write(folder / "hip10_5.json", dict(hip_limit_deg=move.hip_limit_deg, attempts=attempts))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path, default=UNPACKED)
    p.add_argument("--output", type=Path, default=OUT)
    p.add_argument("--rates-only", action="store_true", help="Four numerical controls, no meshes")
    args = p.parse_args()
    rows = rate_checks(args.output)
    for row in rows:
        print(row["name"], row["dt_s"], row["joint"], f"{row['swing_ratio']:.2%}", flush=True)
    if not args.rates_only:
        with ProcessPoolExecutor(1) as pool:
            trial = pool.submit(hip_control, args.output, args.archive)
            flights = run(args.output, args.archive, move=quick(), integrate=simulate)
            trial.result()
        for data in flights:
            if data["t30_s"] - data["overlap"]["trim_s"] < 2 * PERIOD:
                raise ArithmeticError("The short draw lost its two-tick readiness margin")


if __name__ == "__main__":
    main()
