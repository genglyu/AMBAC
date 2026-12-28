"""Reproducible O-20 free-flight comparisons and worst-direction stopping times."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial

import numpy as np
from scipy.spatial.transform import Rotation

from .experiment import save_csv
from .mission import Weights
from .omni import READY_OPTIONS, move, pulse, save
from .omni_curve import fly_curve
from .omni_feedback import guided
from .omni_map import GUARD, MOUNT, STANCES, make, radial, read_map
from .omni_sweep import unfold
from .omni_trim import corrected
from .origin_study import write_json
from .verniers import OUT, Supply, lengths, unit

MIXED = (17.0, -21.0, 33.0)
SLANT = (0.16, -0.24, 0.12)


def diameter(planes):
    """Worst round-trip reciprocal thrust over all directions.

    If P={x: a_i.x <= 1}, 1/rho(n)+1/rho(-n)
    = max_{ij} (a_i-a_j).n. The largest value is a diameter of the polar.
    """
    P = np.array(planes)
    if np.any(P[:, 3] >= -1.0e-9):
        raise ValueError("No neighborhood of zero effort")
    A = P[:, :3] / -P[:, 3:]
    dist = lengths(A[:, None] - A[None, :])
    a, b = np.unravel_index(dist.argmax(), dist.shape)
    n = unit(A[a] - A[b])
    val = dist[a, b]
    if abs(val - 1 / radial(P, n) - 1 / radial(P, -n)) > 1.0e-7:
        raise AssertionError("Inconsistent polar diameter")
    return val, n


def timing(job):
    name, mount = job
    rig, supply = make(mount)
    row = read_map(name, mount)
    q = np.array(row["q"])
    geom = rig.geometry(q, extra=GUARD)
    lp = geom.allocator(supply)
    lost = []
    for side in ("left", "right"):
        power = supply.shoulder if supply.side in ("both", side) else 0.0
        alt = geom.allocator(Supply(power, supply.total, side))
        lost.append(alt.ball()["lower"])
    val, n = diameter(row["force_planes"])
    push, brake = lp.radial(n)[0], lp.radial(-n)[0]
    if abs(1 / push + 1 / brake - val) > 1.0e-6:
        raise AssertionError("LP disagrees with the worst-case timing")
    k = np.sqrt(2 * rig.mass * 0.001 * val)
    p = (row["prep"] or {}).get("seconds", 0.0)
    return dict(
        stance=name,
        mount=mount,
        prep_s=p,
        only_warm=name not in READY_OPTIONS,
        worst_k=k,
        worst_20cm_s=k * np.sqrt(0.2),
        cold_20cm_s=p + k * np.sqrt(0.2) if name in READY_OPTIONS else None,
        ux=n[0],
        uy=n[1],
        uz=n[2],
        push_kN=push,
        brake_kN=brake,
        loss_left_kN=lost[1],
        loss_right_kN=lost[0],
        one_out_kN=min(lost),
    )


def cases():
    return dict(
        omni_spread=partial(unfold, "side", (0.0, 0.2, 0.0)),
        omni_sweep=partial(unfold, "side"),
        omni_rush=partial(unfold, "clear"),
        omni_unfold=partial(unfold, "rapid"),
        omni_oblique=partial(unfold, "rapid", SLANT),
        omni_port=partial(move, "side", vector=(0.0, 0.2, 0.0)),
        omni_mid=partial(unfold, "standby"),
        omni_rapid=partial(move, "rapid"),
        omni_home=partial(move, "home"),
        omni_clear=partial(move, "clear"),
        omni_standby=partial(move, "standby"),
        omni_side=partial(move, "side"),
        omni_moment=partial(move, "moment"),
        omni_sphere=partial(move, "sphere"),
        omni_tuck=partial(move, "tuck"),
        omni_full=partial(move, "full90", warm=True),
        omni_bend=partial(move, "bend", warm=True),
        omni_fixed=partial(move, "rapid", "collar"),
        omni_off=partial(move, "rapid", "off"),
        omni_warm=partial(move, "side", warm=True),
        omni_normal=partial(move, "standby", warm=True),
        omni_failover=partial(move, "standby", "off", warm=True),
        omni_raw=partial(pulse, False),
        omni_trim=partial(pulse, True),
        omni_saving=partial(move, "rapid", weights=Weights()),
        omni_diag=partial(move, "rapid", vector=SLANT),
        omni_turn=partial(
            move, "rapid", vector=SLANT, goal=Rotation.from_euler("ZYX", MIXED, degrees=True)
        ),
        omni_after=partial(
            move, "rapid", vector=SLANT, goal=Rotation.from_euler("ZYX", MIXED, degrees=True), after=True
        ),
        omni_slowturn=partial(
            move,
            "rapid",
            vector=SLANT,
            goal=Rotation.from_euler("ZYX", MIXED, degrees=True),
            weights=Weights(),
        ),
        omni_nominal=partial(guided),
        omni_blind=partial(guided, fault=True, tracking=False),
        omni_feedback=partial(guided, fault=True),
        omni_limited=partial(guided, "rapid", fault=True, strict=False),
        omni_replan=partial(guided, "rapid", fault=True, replan=True),
        omni_late=partial(guided, "rapid", fault=True, replan=True, detection=5),
        omni_prior=partial(guided, "side", fault=True),
        omni_mixed=partial(move, "mixed"),
        omni_ready6=partial(guided, "mixed"),
        omni_spare6=partial(guided, "mixed", mount="off"),
        omni_reverse=partial(move, "rapid", goal=Rotation.from_euler("Z", 180, degrees=True), warm=True),
        omni_revlater=partial(
            move, "rapid", goal=Rotation.from_euler("Z", 180, degrees=True), warm=True, after=True
        ),
        omni_reveco=partial(
            move, "rapid", goal=Rotation.from_euler("Z", 180, degrees=True), warm=True, weights=Weights()
        ),
        omni_revservo=partial(guided, "rapid", (0.0, -0.20, 0.0), (180.0, 0.0, 0.0)),
        omni_binary=partial(corrected, 5.0, False, "locked"),
        omni_fine=partial(corrected, 5.0, False, "late"),
        omni_quiet=partial(corrected, 5.0, False, "spread"),
        omni_bitloss=partial(corrected, 10.0, True, "spread"),
        omni_curve=partial(fly_curve, "mixed"),
        omni_curveflat=partial(fly_curve, "mixed", optimized=False),
        omni_curveoff=partial(fly_curve, "mixed", "off"),
        omni_curvematch=partial(fly_curve, "mixed", pace_from_off=True),
        omni_curveside=partial(fly_curve, "side"),
        omni_rapidmatch=partial(fly_curve, "rapid", pace_from_off=True),
        omni_rapidoff=partial(fly_curve, "rapid", "off"),
    )


FAILED = ("omni_raw", "omni_blind", "omni_limited", "omni_binary")


def study(key):
    call = cases()[key]
    ref = call()
    if ref.stats["arrived"] != (key not in FAILED):
        raise AssertionError("Unexpected hold result for " + key)
    alt = call(resolution=2)
    if ref.stats["arrived"] != alt.stats["arrived"]:
        raise AssertionError("Hold changed on timestep refinement")
    audit = dict(case=key)
    for metric in (
        "hold_position_m",
        "hold_velocity_m_s",
        "hold_error_deg",
        "hold_rate_deg_s",
        "fuel_kg",
        "work_kJ",
        "peak_angle_deg",
        "peak_rate_deg_s",
        "total_s",
    ):
        audit[metric] = abs(alt.stats[metric] - ref.stats[metric])
    save(ref, OUT / "flights", key)
    s = ref.stats
    row = dict(
        case=key,
        stance=s["stance"],
        mount=s["mount"],
        kind=s["kind"],
        warm=s["warm"],
        arrived=s["arrived"],
    )
    for k in (
        "total_s",
        "prep_s",
        "shoulder_on_s",
        "unfold_m",
        "route_s",
        "curve_length_m",
        "curve_optimized",
        "curve_peak",
        "pace_from_off",
        "turn_s",
        "cycles",
        "rotation_deg",
        "hold_s",
        "fuel_kg",
        "work_kJ",
        "cost",
        "peak_angle_deg",
        "cutoff_angle_deg",
        "cutoff_rate_deg_s",
        "hold_error_deg",
        "hold_rate_deg_s",
        "joint_drift_deg",
        "hold_position_m",
        "hold_velocity_m_s",
        "max_speed_m_s",
        "peak_supply_kN",
        "torque_Nm",
        "rate_deg_s",
        "H_error_Nms",
        "P_error_Ns",
        "energy_error_J",
        "clearance_m",
        "plume_lower_m",
        "bit_ms",
        "peak_tracking_deg",
        "peak_tracking_mm",
        "max_delta_deg",
        "fault_s",
        "detection_s",
        "error_mm",
        "error_deg",
        "clipped",
        "force_min",
        "moment_min",
    ):
        row[k] = s.get(k)
    for k in ("push_s", "coast_s", "brake_s", "push_kN", "brake_kN"):
        row[k] = s.get("burn", {}).get(k)
    print(
        f"{key}  {s['total_s']:.2f}s {s['fuel_kg']:.3f}kg  {s['work_kJ']:.1f}kJ  {s['arrived']}",
        flush=True,
    )
    return row, audit


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=8)
    args = ap.parse_args()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        times = list(pool.map(timing, [(n, m) for n in STANCES for m in MOUNT]))
        save_csv(OUT / "times.csv", times)
        result = list(pool.map(study, cases()))
    rows, audit = zip(*result, strict=True)
    save_csv(OUT / "flights.csv", rows)
    save_csv(OUT / "refinement.csv", audit)
    write_json(
        OUT / "index.json",
        dict(cases=list(cases()), controls=list(FAILED), guard_m=GUARD, stances=STANCES, mounts=MOUNT),
    )


if __name__ == "__main__":
    main()
