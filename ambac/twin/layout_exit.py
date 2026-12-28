"""Matched rearward departures with back/sole, back/calf and retrofitted jets.

All layouts pass the same inertial point with the same velocity at 11.2 s.
They have different trim postures and pitch angles. Holding a fixed upper
body pose for all three would suppress the red vehicle's usable axial thrust.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .build import write
from .common import D2R
from .effort import Vehicle
from .envelope import Envelope
from .flight import norm
from .mobility import table
from .retreat import AFT, CORRIDOR, LEAN, PUSH, RESERVE, Exit, horizon, ray, trim
from .retreat_study import FOLDER as RETREAT
from .retreat_study import measure
from .vector import Limits

FOLDER = RETREAT.parent / "layouts"
# The two red versions deliberately share the same mechanical limb motion.
RED = D2R * np.array([118, 9, 0, 70] * 2 + [-42, 31, 11, 39, 19, 45] * 2)
LAYOUTS = {
    "rx_gate": ("rx78", "native", PUSH, LEAN),
    "zaku_gate": ("zaku", "native", RED, 167.0),
    "kit_gate": ("zaku", "kit", RED, 162.5),
}
FLEX = (16.0, -12.0, 24.0, 32.0, -8.0, 3)
ENTRY = np.vstack([60.0 * AFT, 24.0 * AFT])
TIME = 11.2


def full_power(name):
    """Reserve 0.15 degrees of motion on both red nozzle families."""
    key, variant, q, angle = LAYOUTS[name]
    if key == "rx78":
        return trim()
    r = Vehicle(key, variant, rcs_scale=0.0)
    e = Envelope(r, q, limits=Limits(14.85, 9.85))
    f, z = e.ray(ray(angle))
    levels = e.command(z)
    if np.max(abs(levels - r.caps)) > 0.01 or e.max_gap > 1.0e-4:
        raise ArithmeticError("Full-power trim unavailable")
    return e.ids.copy(), r.steering_axes.copy(), f * 1.0e3 / r.mass, levels


def departure(name):
    key, variant, q, tilt = LAYOUTS[name]
    p = Exit(
        30.0,
        15.0,
        12.0,
        46.0,
        direction=-1.0,
        lean=10.0,
        open_s=1.2,
        tilt=tilt,
        stance=q,
        fold=FLEX,
        nozzles=full_power(name),
        vehicle=key,
    )
    r = Vehicle(key, variant)
    horizon(p, r, limit=CORRIDOR, reserve=RESERVE, no_advance=True, gate=(2, 60.0), entry_state=ENTRY)
    return p, r


def run(args):
    name, resolution = args
    p, r = departure(name)
    m = measure(p, r, name, resolution, output=FOLDER)
    gate = m["stages"][1]
    dp, dv = norm(np.asarray([gate["position_m"], gate["velocity_m_s"]]) - ENTRY)
    r.steering_axes = p.target
    state = r.at(LAYOUTS[name][2])
    f = state.n * np.where(r.aux, 0.0, r.caps)[:, None] * 0.001
    tau = np.cross(state.r - state.c, f)
    if (
        norm(tau.sum(0)) > 1.0e-4
        or norm(f.sum(0) - p.boost * 0.001 * r.mass * ray(p.stages[-1].pitch)) > 1.0e-4
    ):
        raise ArithmeticError("Untrimmed final stage")
    m.update(
        gate_position_error_m=float(dp),
        gate_speed_error_m_s=float(dv),
        tilt_deg=p.stages[-1].pitch,
        axial_accel_m_s2=float(p.boost),
        main_kNm=float(tau[r.main, 1].sum()),
        leg_kNm=float(tau[r.leg, 1].sum()),
        q_end_deg=(LAYOUTS[name][2] / D2R).tolist(),
    )
    # The first study's field "sole" covered all leg jets. Name these
    # explicitly since this study includes calf and mixed installations.
    for stage in m["stages"]:
        for prefix in ("min", "mean"):
            stage[prefix + "_leg_kN"] = stage.pop(prefix + "_sole_kN")
    if not m["passed"] or dp > 0.0001 or dv > 0.00001 or abs(gate["t_s"] - TIME) > 1.0e-8:
        raise ArithmeticError("Failed matched entry " + name)
    return m


def cross_check():
    """Swap postures in all nine combinations. No RCS in this static test."""
    data = []
    for name, (key, variant, _, _) in LAYOUTS.items():
        for target, (_, _, q, angle) in LAYOUTS.items():
            r = Vehicle(key, variant, rcs_scale=0.0)
            e = Envelope(r, q)
            f, z = e.ray(ray(angle))
            levels = norm(e.unpack(z))
            if e.max_gap > 1.0e-4:
                raise ArithmeticError("Unresolved static limit")
            data.append(
                dict(
                    id=name,
                    pose=target,
                    tilt_deg=angle,
                    axial_kN=float(max(0.0, f)),
                    main_kN=float(levels[r.main].sum()),
                    leg_kN=float(levels[r.leg].sum()),
                    acceleration_m_s2=float(max(0.0, f) * 1.0e3 / r.mass),
                    gap_kN=float(e.max_gap),
                )
            )
    return data


def study(workers):
    FOLDER.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(min(6, workers)) as pool:
        rows = list(pool.map(run, [(k, res) for res in (1, 2) for k in LAYOUTS]))
    cases, fine = ({a["id"]: a for a in rows if a["resolution"] == res} for res in (1, 2))
    matrix = cross_check()
    with np.load(FOLDER / "zaku_gate.npz") as a, np.load(FOLDER / "kit_gate.npz") as b:
        joint_difference = float(abs(a["qpos"][:, 7:] - b["qpos"][:, 7:]).max() / D2R)
    if joint_difference > 0.001:
        raise ArithmeticError("Changed joint profile")
    write(
        FOLDER / "summary.json",
        dict(
            cases=cases,
            half_step=fine,
            static=matrix,
            gate_s=TIME,
            entry=ENTRY.tolist(),
            flex=FLEX,
            joint_difference_deg=joint_difference,
        ),
    )
    table(FOLDER / "static.csv", matrix)
    table(
        FOLDER / "summary.csv",
        [
            dict(
                **{
                    k: a[k]
                    for k in (
                        "id",
                        "resolution",
                        "tilt_deg",
                        "total_s",
                        "gate_position_error_m",
                        "gate_speed_error_m_s",
                        "axial_accel_m_s2",
                        "main_kNm",
                        "leg_kNm",
                        "reserve",
                        "speed_m_s",
                        "rear_m",
                        "fuel_kg",
                        "work_kJ",
                        "hold_error_deg",
                        "hold_rate_deg_s",
                        "passed",
                    )
                },
                **{
                    k: a["exit_course"][k]
                    for k in ("min_radius_m", "radius_speed_m_s", "velocity_error_deg")
                },
            )
            for a in rows
        ],
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=6)
    study(parser.parse_args().workers)
