"""Continuous reverse thrust, rolled and pitched exits, upright versus flip stops."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import lru_cache

import numpy as np
from scipy.spatial.transform import Rotation

from . import OUT
from .boost import burn
from .build import write
from .clearance import audit
from .common import D2R, G0, ISP
from .effort import Vehicle
from .envelope import Envelope
from .flight import flight, norm
from .mobility import read, table
from .path import ready
from .retreat import (
    AFT,
    CORRIDOR,
    DISTANCES,
    DT,
    LEAN,
    PUSH,
    RESERVE,
    SETTLE,
    Exit,
    brake,
    clocks,
    depart,
    horizon,
    ray,
    stop_span,
    straight,
    trim,
)
from .vector import Limits

FOLDER = OUT / "operations" / "retreat"
BENDS = {
    "arc": (30.0, 15.0, 12.0, 46.0, -1.0),
    "mirror": (-30.0, 15.0, 12.0, 46.0, 1.0),
    "flat": (30.0, 0.0, 10.0, 46.0, 1.0),
    "arc45": (45.0, 0.0, 13.6, 54.0, -1.0),
}
# These comparisons share the identical approach, exit direction,
# turn shape and end time. Only the handover time and throttle vary.
HANDOVER = 8.04
TIMING = {"turn_now": (0.0, 0.0)}
for tick in range(4, 121, 4):
    TIMING[f"coast_{tick:03}"] = (tick / 100.0, 0.0)
    TIMING[f"fire_{tick:03}"] = (tick / 100.0, 0.9)
ESCAPES = ("dash", "pitch", "roll", "plain", "matched", *BENDS, *TIMING)


def timed_exit(delay):
    return Exit(
        30.0, 15.0, round(20.8 - HANDOVER - delay, 2), 58.0, open_s=round(HANDOVER - 8.0 + delay, 2)
    )


@lru_cache(maxsize=1)
def approach_speed():
    plan = timed_exit(0.0)
    horizon(plan, Vehicle("rx78"), limit=CORRIDOR, reserve=RESERVE, no_advance=True, gate=(2, 30.0))
    v = plan.v[1 : round(HANDOVER / DT) + 1].copy()
    if norm(v[-1, 1:]) > 1.0e-6:
        raise ArithmeticError("Untrimmed entry speed")
    v[-1, 1:] = 0.0
    return v


def delayed_exit(name):
    delay, throttle = TIMING[name]
    plan = timed_exit(delay)
    approach = approach_speed()
    n = round(delay / DT)
    tail = approach[-1] + (DT * throttle * plan.boost * np.arange(1, n + 1)[:, None]) * AFT
    return plan, np.vstack([approach, tail])


def tilt_curve():
    """Hold the body at each tilt. No vertical or lateral acceleration."""
    result = []
    for name, q in [("ready", ready()), ("push", PUSH)]:
        for delay in (0.0, 0.5):
            rig = Vehicle("rx78")
            e = Envelope(rig, q, delay)
            for tilt in range(181):
                f, z = e.ray(ray(tilt))
                u = norm(e.unpack(z))
                result.append(
                    dict(
                        stance=name,
                        preaim_s=delay,
                        tilt_deg=tilt,
                        a_m_s2=f * 1000.0 / rig.mass,
                        main_kN=u[rig.main].sum(),
                        sole_kN=u[rig.leg].sum(),
                        rcs_kN=u[rig.aux].sum(),
                    )
                )
    ids, axes, accel, levels = trim()
    r = Vehicle("rx78")
    r.steering = depart("dash")
    r.steering_axes = axes
    x = r.at(PUSH)
    p = x.r - x.c
    F = x.n * levels[:, None]
    M = np.cross(p, F)
    a = burn(r, PUSH, levels, ray(LEAN))
    if norm(a["velocity_m_s"] - ray(LEAN) * accel) > 1.0e-6 or a["angle_deg"] > 1.0e-6:
        raise AssertionError("Bad trim")
    info = dict(
        q_deg=(PUSH / D2R).tolist(),
        angles_deg=LEAN,
        accel_m_s2=accel,
        jets=[r.names[j] for j in ids],
        local=axes.tolist(),
        main_deviation_deg=float(np.arccos(x.n[0] @ ray(LEAN)) / D2R),
        sole_deviation_deg=(np.arccos(x.n[r.leg] @ ray(LEAN)) / D2R).tolist(),
        main_kNm=(M[r.main].sum(0) * 0.001).tolist(),
        sole_kNm=(M[r.leg].sum(0) * 0.001).tolist(),
        main_kN=(F[r.main].sum(0) * 0.001).tolist(),
        sole_kN=(F[r.leg].sum(0) * 0.001).tolist(),
        measured=a,
        levels_N=levels.tolist(),
    )
    write(FOLDER / "trim.json", info)
    table(FOLDER / "lean.csv", result)
    write(FOLDER / "lean.json", result)
    return info


def job(args):
    name, distance, resolution, clock = args
    rig = Vehicle("rx78")
    prefix = None
    if name == "direct":
        plan = straight(rig, distance)
    else:
        if name in TIMING:
            plan, prefix = delayed_exit(name)
        elif name in BENDS:
            yaw, el, span, over, bank = BENDS[name]
            plan = Exit(yaw, el, span, over, direction=bank)
        else:
            plan = brake(clock) if name == "flip" else depart(name)
        horizon(
            plan,
            rig,
            distance=distance,
            limit=CORRIDOR,
            reserve=RESERVE,
            no_advance=True,
            entry_velocity=prefix,
            gate=(2, 30.0) if name in ESCAPES and name != "dash" else None,
        )
    return measure(plan, rig, name, resolution, distance=distance, clock=clock, output=FOLDER)


def measure(plan, rig, name, resolution, *, distance=None, clock=None, output, prototype=None):
    """Replay an already planned exit or stop without modifying its state."""
    key = name if distance is None else f"{name}_{int(distance)}"
    bend = isinstance(plan, Exit)
    duration = round(plan.T / DT) * DT
    settle = SETTLE if distance is not None else 0.0
    z, meta = flight(rig, plan, duration, settle=settle, coast=2.0, resolution=resolution)
    dt = meta["step_s"]
    stop = round((duration + settle) / dt)
    ix = np.rint(plan.times / dt).astype(int)
    pos = z["com"]
    v = z["velocity"]
    R = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
    u = z["u"]
    g = z["gimbal"]
    tilt = 2.0 * np.arcsin(np.clip(norm(g - plan.nominal) * 0.5, 0.0, 1.0)) / D2R
    rate = 2.0 * np.arcsin(np.clip(norm(np.diff(g, axis=0)) * 0.5, 0.0, 1.0)) / D2R / dt
    m = rig.main[plan.ids]
    steering = {j: g[:, i] for i, j in enumerate(plan.ids)}
    check = audit(rig.key, z["qpos"][:, 7:], u > 0.0001, steering=steering, prototype=prototype)
    lim = Limits()
    maxima = dict(
        main_angle=float(tilt[:, m].max()),
        leg_angle=float(tilt[:, ~m].max(initial=0.0)),
        main_velocity=float(rate[:, m].max()),
        leg_velocity=float(rate[:, ~m].max(initial=0.0)),
    )
    limitcheck = max(
        maxima["main_angle"] - lim.main_deg,
        maxima["leg_angle"] - lim.leg_deg,
        maxima["main_velocity"] - lim.main_deg_s,
        maxima["leg_velocity"] - lim.leg_deg_s,
    )
    profile = dict(
        ids=plan.ids.tolist(),
        names=[rig.names[j] for j in plan.ids],
        nominal_axes=plan.nominal.tolist(),
        limits=asdict(lim),
        **maxima,
    )
    phases = []
    for j, (s, i) in enumerate(zip(plan.stages, ix[1:], strict=True)):
        sel = slice(ix[j], i)
        row = dict(
            key=s.label,
            t_s=float(z["t"][i]),
            pitch_deg=s.pitch,
            bank_deg=s.roll,
            position_m=pos[i].tolist(),
            velocity_m_s=v[i].tolist(),
            rear_m=float(-pos[i, 0]),
            rear_speed_m_s=float(-v[i, 0]),
            speed_m_s=float(norm(v[i])),
            fuel_kg=float(z["integrals"][i, 9] / (ISP * G0)),
            forward=R[i].apply([1.0, 0.0, 0.0]).tolist(),
            min_main_kN=float(u[sel][:, rig.main].sum(1).min() * 0.001),
            min_sole_kN=float(u[sel][:, rig.leg].sum(1).min() * 0.001),
            mean_main_kN=float(u[sel][:, rig.main].sum(1).mean() * 0.001),
            mean_sole_kN=float(u[sel][:, rig.leg].sum(1).mean() * 0.001),
            mean_rcs_kN=float(u[sel][:, rig.aux].sum(1).mean() * 0.001),
        )
        phases.append(row)
    residual = norm(v[stop:] - plan.v[-1]).max()
    drift = norm(pos[stop:] - (plan.p[-1] + (z["t"][stop:] - z["t"][stop])[:, None] * plan.v[-1])).max()
    final = phases[-1]
    approach = pos[: ix[2] + 1] if bend else pos
    y = abs(approach[:, 1:]).max(0)
    course = None
    if bend:
        # Motion of the center of mass, separately from the changing hull
        # axes. Compute curvature over the complete 25 Hz valve intervals.
        idx = np.arange(ix[2], ix[-2] + 1, round(DT / dt))
        avg = 0.5 * (v[idx[1:]] + v[idx[:-1]])
        acc = np.diff(v[idx], axis=0) / DT
        side_acc = norm(np.cross(avg, acc)) / norm(avg)
        radius = norm(avg) ** 2 / np.maximum(side_acc, 1.0e-12)
        tight = radius.argmin()
        normal = plan.exit_axis

        def angle(axis):
            return float(np.arctan2(norm(np.cross(axis, normal)), axis @ normal) / D2R)

        course = dict(
            azimuth_deg=plan.azimuth,
            elevation_deg=plan.elevation,
            pulse_deg=plan.over,
            bank_deg=plan.stages[-1].roll,
            direction=normal.tolist(),
            entry_speed_m_s=float(norm(v[ix[2]])),
            final_speed_m_s=float(norm(v[stop])),
            exit_velocity_m_s=v[stop].tolist(),
            total_angle_deg=angle(AFT),
            velocity_error_deg=angle(v[stop]),
            thrust_error_deg=angle(z["force"][stop - 1]),
            min_radius_m=float(radius[tight]),
            radius_speed_m_s=float(norm(avg[tight])),
            radius_time_s=float(z["t"][idx[tight]] + DT * 0.5),
            radius_normal_m_s2=float(side_acc[tight]),
            # The highest lateral acceleration can occur at a higher speed,
            # long after the point of maximum trajectory curvature.
            normal_accel_m_s2=float(side_acc.max()),
            normal_peak_time_s=float(z["t"][idx[side_acc.argmax()]] + DT * 0.5),
            axial_speed_min=float((-v[idx, 0]).min()),
        )
        if name in TIMING:
            delay, level = TIMING[name]
            course.update(delay_s=delay, preburn_fraction=level, handover_s=HANDOVER)
        terminal_ok = bool(
            max(course["velocity_error_deg"], course["thrust_error_deg"]) < 0.0001
            and norm(v[ix[2], 1:]) < 0.005
            and pos[ix[2], 0] < -29.999
        )
    else:
        terminal_ok = norm(pos[stop, 1:]) < 0.0001
    ahead = v[:, 0].max()
    milestones = {}
    for d in (10, 20, 30, 40, 50, 60, 80, 100, 120, 200, 400, 600):
        crossed = np.flatnonzero(-pos[: stop + 1, 0] >= d)
        if len(crossed):
            j = crossed[0]
            milestones[str(d)] = float(np.interp(d, -pos[j - 1 : j + 1, 0], z["t"][j - 1 : j + 1]))
    requested = getattr(plan, "sustained", rig.caps)
    passed = bool(
        check["passed"]
        and limitcheck < 1.0e-5
        and meta["hold_rate_deg_s"] < 0.001
        and meta["hold_error_deg"] < 0.001
        and residual < 1.0e-5
        and drift < 0.0001
        and max(y) < 4.0
        and ahead < 0.0001
        and meta["reserve"] > 0.05
        and terminal_ok
        and max(meta["energy_error_J"], meta["P_error_Ns"], meta["H_error_Nms"]) < 1.0
        and (
            distance is not None
            or (
                final["min_main_kN"] > requested[rig.main].sum() * 0.001 - 0.001
                and final["min_sole_kN"] > requested[rig.leg].sum() * 0.001 - 0.001
            )
        )
        and (distance is None or (abs(pos[stop, 0] + distance) < 0.0001 and meta["hold_pass"]))
    )
    meta = {
        k: v
        for k, v in meta.items()
        if k not in ("hold_pass", "hold_error_m", "hold_speed_m_s", "sim_seconds", "update_ms", "p95_ms")
    }
    meta.update(
        solver=getattr(plan, "solver", None),
        max_violation=getattr(plan, "max_violation", None),
        id=key,
        mode=name,
        distance_goal_m=distance,
        phase_clock_s=clock,
        resolution=resolution,
        exit_course=course,
        gate30_s=milestones.get("30"),
        milestones=milestones,
        stages=phases,
        gimbal=profile,
        geometry=check,
        coast_error_m=float(drift),
        velocity_error_m_s=float(residual),
        normal_y_m=float(y[0]),
        normal_z_m=float(y[1]),
        peak_forward_m_s=float(ahead),
        no_slew_full_throttle_s=getattr(plan, "no_slew_s", None),
        rear_m=-float(pos[stop, 0]),
        rear_speed_m_s=-float(v[stop, 0]),
        caps=rig.caps.tolist(),
        passed=passed,
    )
    if resolution == 1:
        np.savez_compressed(
            output / (key + ".npz"),
            **{
                k: z[k]
                for k in (
                    "t",
                    "qpos",
                    "qvel",
                    "com",
                    "velocity",
                    "force",
                    "moment",
                    "tau",
                    "u",
                    "gimbal",
                    "integrals",
                    "H",
                    "p_cmd",
                    "v_cmd",
                    "q_cmd",
                    "r_cmd",
                    "energy",
                )
            },
        )
    print(
        key,
        resolution,
        "pass",
        passed,
        "t",
        round(meta["total_s"], 2),
        "speed",
        round(meta["speed_m_s"], 2),
        "fuel",
        round(meta["fuel_kg"], 2),
        "coast",
        float("%.2g" % drift),
        float("%.2g" % residual),
        "conservation",
        round(meta["energy_error_J"], 4),
        check["plume"],
        flush=True,
    )
    return meta


def study(workers=10, reuse=False):
    FOLDER.mkdir(exist_ok=True, parents=True)
    trim_info = tilt_curve()
    with ProcessPoolExecutor(workers) as pool:
        file = FOLDER / "spans.json"
        if reuse and file.is_file():
            spans = read(file)
        else:
            spans = list(pool.map(stop_span, clocks()))
            write(file, spans)
        trials = [(name, None, None) for name in ESCAPES]
        for d in DISTANCES:
            feasible = [
                r for r in spans if "minimum" in r and r["minimum"] + 0.01 <= d <= r["maximum"] - 0.01
            ]
            if not feasible:
                raise ValueError(f"No timing for {d} m")
            optimal = min(feasible, key=lambda a: sum(a["clock"]))
            trials.extend([("direct", d, None), ("flip", d, optimal["clock"])])
        rows = list(pool.map(job, [(k, d, j, c) for j in [1, 2] for k, d, c in trials]))
    main = {r["id"]: r for r in rows if r["resolution"] == 1}
    fine = {r["id"]: r for r in rows if r["resolution"] == 2}
    timing = []
    index = round(HANDOVER / main["turn_now"]["step_s"])
    with np.load(FOLDER / "turn_now.npz") as z:
        initial = {k: z[k][: index + 1] for k in ("qpos", "qvel", "com", "velocity")}
    for k, (delay, throttle) in TIMING.items():
        a = main[k]
        entry = a["stages"][1]
        c = a["exit_course"]
        with np.load(FOLDER / (k + ".npz")) as z:
            dev = max(float(abs(z[g][: len(v)] - v).max()) for g, v in initial.items())
        if dev > 1.0e-5:
            raise ArithmeticError("Approach changed")
        timing.append(
            dict(
                id=k,
                delay_s=delay,
                level=throttle,
                turn_s=entry["t_s"],
                separation_m=entry["rear_m"],
                entry_speed_m_s=entry["speed_m_s"],
                final_speed_m_s=c["final_speed_m_s"],
                min_radius_m=c["min_radius_m"],
                fuel_kg=a["fuel_kg"],
                work_kJ=a["work_kJ"],
                prefix_error=dev,
                solver=a["solver"],
                max_violation=a["max_violation"],
            )
        )
    table(FOLDER / "timing.csv", timing)
    write(
        FOLDER / "summary.json",
        dict(cases=main, half_step=fine, trim=trim_info, distances_m=DISTANCES, timing=timing),
    )
    keys = [
        "id",
        "resolution",
        "total_s",
        "route_s",
        "rear_m",
        "rear_speed_m_s",
        "speed_m_s",
        "gate30_s",
        "fuel_kg",
        "work_kJ",
        "normal_y_m",
        "normal_z_m",
        "peak_forward_m_s",
        "coast_error_m",
        "velocity_error_m_s",
        "hold_error_deg",
        "hold_rate_deg_s",
        "passed",
    ]
    table(FOLDER / "summary.csv", rows, keys)
    if any(not a["passed"] for a in rows):
        raise ArithmeticError("Retreat flight failed " + str([r["id"] for r in rows if not r["passed"]]))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--reuse", action="store_true")
    args = ap.parse_args()
    study(args.workers, args.reuse)
