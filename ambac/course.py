"""Solve, rank and replay a continuous 3-D velocity and attitude mission.

The three pulses use the same four *one-way* groups on the backpack and
soles. Between them all engines are off. All seven phases plus the final
unpowered drift run on a single mjData, without editing its state.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path

import mujoco as mj
import numpy as np

from .boost import get
from .course_search import BASE, attitude
from .dynamics import G0, ISP
from .experiment import save_csv
from .mission import Options, Weights
from .origin import GENERATOR
from .origin_study import write_json
from .origin_verify import bound_gap
from .propulsion import BUDGET, plumes
from .release import ramp
from .retiming import Clock, Profile
from .simulate import simulate
from .soles import HOME, Action, Drive, Rig
from .spatial import quaternion, rotation
from .steering import FASTEST
from .steering import Path as Turn

COSTS = dict(
    fast=FASTEST,
    trade=replace(FASTEST, weights=Weights()),
    thrifty=replace(FASTEST, weights=Weights(1.0, 0.0, 1.0)),
    heavy=replace(FASTEST, cap=1.0e6, rate=360.0),
    limited=replace(FASTEST, cap=1.0e6, rate=360.0, power_limit=GENERATOR),
)
SEGMENTS = ("deploy", "accelerate", "redirect", "divert", "reverse", "brake", "settle")
MODELS = ("quick90", "near90", "full90")


def read(file):
    return json.loads(file.read_text())


def settings(d):
    return Options(**{**d, "weights": Weights(**d["weights"])})


def norm(a):
    return np.linalg.norm(a, axis=-1)


def reserve(rig, q):
    return float(np.min(np.minimum(q - rig.low, rig.high - q) / (rig.high - rig.low)))


def pulses(rig, trim, targets):
    """Burn times from vector increments, with the propellant of each engine."""
    phases = []
    for name, dv in zip(trim, np.diff(np.vstack((np.zeros(3), targets)), axis=0), strict=True):
        q, u = get(name)
        force, moment, tau = rig.fields(q, u)
        T = norm(dv) * rig.m.body_mass.sum() / norm(force)
        if norm(moment) > 0.01 or np.max(u) > 1.00000001 or u.min() < 0.0 or T <= 0.0:
            raise ValueError("Invalid trim")
        phases.append(
            dict(
                name=name,
                seconds=T,
                dv=dv.tolist(),
                fuel_kg=T * (u @ BUDGET) / (ISP * G0),
                net_N=norm(force),
                torque_Nm=np.max(abs(tau)),
                levels=u.tolist(),
            )
        )
    return phases


def predict_turn(task):
    key, p, options = task
    rig = Rig(90.0)
    path = Turn(**p)
    profile = Profile(rig.c, path)
    results = {}
    for name, opt in options.items():
        clock = profile.design(opt, count=0 if name == "flat" else 21)
        results[name] = (asdict(clock), profile.predict(clock))
    return key, results


def rank(src, options, workers):
    """Cache common trajectory prefixes so every policy sees the same choices."""
    paths = read(src / "families.json")["paths"]
    families = {k: read(src / "settle" / (k + ".json")) for k in paths}
    turns = {}

    def key(p):
        return json.dumps([p["q0"], p["keys"]], separators=(",", ":"))

    for f in families.values():
        for p in f["turns"]:
            turns[key(p)] = p
    with ProcessPoolExecutor(max_workers=workers) as pool:
        estimates = dict(pool.map(predict_turn, [(k, p, options) for k, p in turns.items()]))
    rig = Rig(90.0)
    rows = []
    schedules = {}
    for code, f in families.items():
        pulse = pulses(rig, f["trim"], f["velocity"])
        fuel = sum(x["fuel_kg"] for x in pulse)
        burn = sum(x["seconds"] for x in pulse)
        for name, opt in options.items():
            if any(x["torque_Nm"] > opt.cap for x in pulse):
                continue
            clocks, metrics = zip(*(estimates[key(p)][name] for p in f["turns"]), strict=True)
            work = sum(s["work"] for s in metrics)
            elapsed = sum(s["time"] for s in metrics) + burn
            rows.append(
                dict(
                    profile=name,
                    path=code,
                    reset=f["reset"],
                    trim=" ".join(f["trim"]),
                    loss=opt.weights.loss(fuel, work, elapsed),
                    elapsed_s=elapsed,
                    work_J=work,
                    propellant_kg=fuel,
                    burn_s=burn,
                    peak_power_W=max(s["peak_power"] for s in metrics),
                    reserve=reserve(rig, np.array(f["turns"][-1]["keys"][-1])),
                )
            )
            schedules[name, code] = dict(
                family=code,
                options=asdict(opt),
                clocks=list(clocks),
                burns=pulse,
                predicted=rows[-1],
                **f,
            )
    return rows, schedules


def choose(rows, schedules, custom=False):
    """Keep the fixed-path timing comparison separate from the best-of-library results."""

    def best(profile="fast", reset=False, trim=None, path=None):
        choices = [
            x
            for x in rows
            if x["profile"] == profile
            and x["reset"] == reset
            and (trim is None or x["trim"] == " ".join([trim] * 3))
            and (path is None or x["path"] == path)
        ]
        if choices:
            return schedules[profile, min(choices, key=lambda r: r["loss"])["path"]]

    results = {}
    for name in ("custom",) if custom else COSTS:
        for reset in (False, True):
            plan = best(name, reset)
            if plan:
                results[name + ("_closed" if reset else "")] = plan
    if custom:
        return results
    for trim in MODELS:
        plan = best(trim=trim)
        if plan:
            results[trim] = plan
    if "fast" in results:
        k = results["fast"]["family"]
        results["flat"] = best("flat", path=k)
        results["same_trade"] = best("trade", path=k)
    return results


def cutoff(m, d, goal, coast=2.0, steps=800):
    """No controller is installed for this test. The joints are passive as well."""
    if np.any(d.ctrl) or np.any(d.qfrc_applied) or np.any(d.xfrc_applied):
        raise AssertionError("Actuation during the coast")
    m.opt.timestep = coast / steps
    a = np.empty((steps + 1, 1 + m.nq + m.nv))
    for j in range(steps + 1):
        if j:
            mj.mj_step(m, d)
        a[j] = np.r_[j * m.opt.timestep, d.qpos, d.qvel]
    q = a[:, 1 : 1 + m.nq]
    v = a[:, 1 + m.nq :]
    err = np.rad2deg((goal.inv() * rotation(q[:, 3:7])).magnitude()).max()
    omega = np.rad2deg(norm(v[:, 3:6]).max())
    change = np.rad2deg(abs(q[:, 7:] - q[0, 7:]).max())
    if max(err, omega, change) > 1e-3 or np.any(d.warning.number):
        raise AssertionError(f"Unpowered drift {(err, omega, change)}")
    return a[:: max(1, steps // 40)], dict(
        hold_s=coast, hold_error_deg=err, hold_omega_deg_s=omega, hold_joint_drift_deg=change
    )


def run(plan, resolution=1, *, bound=False):
    rig = Rig(90.0)
    m = rig.m
    d = mj.MjData(m)
    d.qpos[7:] = HOME
    opt = settings(plan["options"])
    goal = attitude(plan["goal"])
    m.actuator_ctrlrange[:] = [-opt.cap, opt.cap]
    states = [np.zeros(3)] + [np.array(v) for v in plan["velocity"]]
    if len(states) != 4 or norm(states[-1]) > 1.0e-10:
        raise ValueError("The course must end at rest")
    runs = []
    stages = []
    checks = []
    v_errors = []
    errors = []
    R = attitude([0, 0, 0])
    for j in range(7):
        i = j // 2
        is_pulse = j % 2 == 1
        turn = Turn(**plan["turns"][i])
        clock = Clock(**plan["clocks"][i])
        t0 = d.time
        if is_pulse:
            burn = plan["burns"][i]
            T = burn["seconds"]
            n = int(resolution * 400)
            q, u = get(burn["name"])
            if np.max(abs(np.array(burn["levels"]) - u)) > 1e-8 or np.max(abs(q - turn.end)) > 1e-8:
                raise ValueError("Inconsistent burn configuration")
            u = np.clip(u, 0.0, 1.0)
            plume = plumes(rig, q, np.zeros(4), u > 1.0e-7, step=0.25, maximum=5.0, sectors=64)
            if plume["first_hit_deg"] is not None:
                raise ValueError(f"Exhaust clipping: {plume}")
            ref = ramp(np.linspace(0.0, 1.0, 2 * n + 1), q, np.zeros(m.nu), T)
        else:
            u = np.zeros(4)
            n = int(resolution * max(1100, 225 * len(turn.keys)))
            T = clock.seconds
            ref = clock.samples(turn, 2 * n)
            R = R * turn.relative
        if np.max(abs(d.qpos[7:] - ref[0, 0])) > 1.0e-6:
            raise ValueError("Broken posture handover")
        m.opt.timestep = T / n
        action = Action(SEGMENTS[j], T, tuple(d.qpos[7:]))
        v = simulate(m, action, np.deg2rad(opt.rate), controller=Drive(m, T, ref, u), state=d)
        v.validate(closed=is_pulse, stationary=True, inertial=False)
        a = v.data
        s = v.stats
        if runs and not (
            np.array_equal(runs[-1].data["qpos"][-1], a["qpos"][0])
            and np.array_equal(runs[-1].data["qvel"][-1], a["qvel"][0])
        ):
            raise AssertionError("State was reset between maneuvers")
        if abs(d.time - t0 - T) > 1.0e-8:
            raise AssertionError("Inconsistent integration clock")
        d.ctrl.fill(0.0)
        d.qfrc_applied.fill(0.0)
        if opt.power_limit and s["stage_peak_power_W"] > opt.power_limit * 1.00001:
            raise AssertionError("Power limit exceeded")
        dv = states[i + 1] - states[i] if is_pulse else np.zeros(3)
        expected_v = states[i] + a["t"][:, None] / T * dv
        expected_x = a["com"][0] + a["t"][:, None] * (states[i] + 0.5 * a["t"][:, None] / T * dv)
        e_v = float(norm(a["com_vel"] - expected_v).max())
        e_x = float(norm(a["com"] - expected_x).max())
        e_r = float(np.rad2deg((R.inv() * rotation(d.qpos[3:7])).magnitude()))
        if e_v > 1.0e-5 or e_x > 1.0e-4 or e_r > 1.0e-3:
            raise AssertionError(f"{SEGMENTS[j]} velocity, position, attitude errors: {e_v, e_x, e_r}")
        v_errors.append(e_v)
        errors.append(e_r)
        if not is_pulse and bound:
            checks.append(dict(phase=SEGMENTS[j], **bound_gap(m, turn, s["min_clearance_m"])))
        fields = (
            "requested_torque_Nm",
            "peak_rate_deg_s",
            "stage_peak_power_W",
            "positive_work_J",
            "propellant_kg",
            "min_clearance_m",
            "final_omega_deg_s",
            "tracking_error_deg",
            "peak_trunk_H_Nms",
            "peak_H_Nms",
            "H_error_Nms",
            "P_error_Ns",
            "energy_error_J",
        )
        stages.append(
            dict(
                name=SEGMENTS[j],
                start_s=t0,
                duration_s=T,
                end_s=d.time,
                steps=n,
                trim=burn["name"] if is_pulse else None,
                powered=is_pulse,
                axis_roll_deg=None if is_pulse or turn.axis is None else np.rad2deg(turn.roll_rad),
                goal=list(quaternion(R)),
                velocity_m_s=a["com_vel"][-1].tolist(),
                com_m=a["com"][-1].tolist(),
                velocity_error_m_s=e_v,
                trajectory_error_m=e_x,
                attitude_error_deg=e_r,
                reserve=reserve(rig, d.qpos[7:]),
                **{k: s[k] for k in fields},
            )
        )
        runs.append(v)
    elapsed = d.time
    hold, tests = cutoff(m, d, goal, steps=800 * resolution)
    mj.mj_forward(m, d)
    mj.mj_subtreeVel(m, d)
    if norm(d.subtree_linvel[1]) > 1.0e-5 or abs(d.time - elapsed - tests["hold_s"]) > 1.0e-8:
        raise AssertionError("Not at rest")
    x0 = runs[0].data["com"][0]
    mass = float(m.body_mass.sum())
    work = sum(r.stats["positive_work_J"] for r in runs)
    fuel = sum(r.stats["propellant_kg"] for r in runs)
    impulse_floor = mass * norm(np.diff(states, axis=0)).sum() / (G0 * ISP)
    if fuel < impulse_floor - 1.0e-6 or abs(plan["predicted"]["propellant_kg"] - fuel) > 1e-6:
        raise AssertionError("Impulse accounting inconsistent with the profile")
    slack = reserve(rig, d.qpos[7:])
    if (plan["reset"] and abs(d.qpos[7:] - HOME).max() > 1.0e-6) or (
        not plan["reset"] and slack < plan["reserve"] - 1.0e-6
    ):
        raise AssertionError("Terminal posture condition not satisfied")

    def largest(key):
        return max(x.stats[key] for x in runs)

    stats = dict(
        total_s=elapsed,
        burn_s=sum(r.stats["duration_s"] for r in runs[1::2]),
        ambac_s=sum(r.stats["duration_s"] for r in runs[::2]),
        mass_kg=mass,
        trim=" ".join(plan["trim"]),
        reset=plan["reset"],
        free_roll=plan["free_roll"],
        loss=opt.weights.loss(fuel, work, elapsed),
        predicted_work_J=plan["predicted"]["work_J"],
        work_J=work,
        propellant_kg=fuel,
        impulse_bound_kg=impulse_floor,
        slack_fraction=slack,
        peak_power_W=largest("stage_peak_power_W"),
        peak_torque_Nm=largest("requested_torque_Nm"),
        rate_cap_deg_s=opt.rate,
        torque_cap_Nm=opt.cap,
        power_cap_W=opt.power_limit,
        peak_rate_deg_s=largest("peak_rate_deg_s"),
        tracking_error_deg=largest("tracking_error_deg"),
        clearance_m=min(r.stats["min_clearance_m"] for r in runs),
        gap_lower_m=min((x["gap_lower_m"] for x in checks), default=None),
        end_speed_m_s=float(norm(d.subtree_linvel[1])),
        max_velocity_error_m_s=max(v_errors),
        max_attitude_error_deg=max(errors),
        H_error_Nms=largest("H_error_Nms"),
        P_error_Ns=largest("P_error_Ns"),
        energy_error_J=largest("energy_error_J"),
        H_max_Nms=largest("peak_H_Nms"),
        trunk_max_Nms=largest("peak_trunk_H_Nms"),
        shift_x_m=d.subtree_com[1, 0] - x0[0],
        shift_y_m=d.subtree_com[1, 1] - x0[1],
        shift_z_m=d.subtree_com[1, 2] - x0[2],
        **tests,
    )
    return dict(stats=stats, stages=stages, bounds=checks), runs, hold


def record(file, runs, hold):
    data = dict(hold=hold)
    for i, r in enumerate(runs):
        a = r.data
        n = 80 if i % 2 else max(100, round(r.stats["duration_s"] * 18))
        ix = np.unique(np.rint(np.linspace(0, len(a["t"]) - 1, n + 1)).astype(int))
        for key in (
            "t",
            "qpos",
            "qvel",
            "com",
            "com_vel",
            "integral",
            "power",
            "H",
            "tau",
            "jet_force",
            "jet_position",
        ):
            data[f"{i}_{key}"] = a[key][ix]
    np.savez_compressed(file, **data)


def check(job):
    name, folder, plan, verify = job
    rec, runs, hold = run(plan, bound=True)
    stats = rec["stats"]
    if verify:
        check, *_ = run(plan, resolution=2)
        ref = check["stats"]
        diff = {
            k: abs(stats[k] - ref[k])
            for k in (
                "end_speed_m_s",
                "hold_error_deg",
                "work_J",
                "propellant_kg",
                "clearance_m",
                "peak_power_W",
            )
        }
        if (
            diff["work_J"] > max(100.0, 0.0002 * stats["work_J"])
            or diff["end_speed_m_s"] > 1.0e-5
            or diff["clearance_m"] > 0.01
        ):
            raise AssertionError(f"Refinement changed results: {diff}")
        rec["refinement"] = dict(stats=ref, difference=diff)
    write_json(folder / (name + ".json"), dict(plan=plan, **rec))
    record(folder / (name + ".npz"), runs, hold)
    print(
        f"{name:16s} {stats['total_s']:6.2f} s {stats['propellant_kg']:.3f} kg {stats['work_J'] * 0.001:.1f} kJ {stats['hold_error_deg']:.2g} deg",
        flush=True,
    )
    return dict(name=name, **stats)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", type=Path, default=BASE / "search")
    p.add_argument("--out", type=Path, default=BASE)
    p.add_argument("--workers", type=int, default=12)
    p.add_argument(
        "--replay", action="store_true", help="Replay final command files without any optimization"
    )
    p.add_argument("--verify", action="store_true", help="Also double the number of integration steps")
    p.add_argument("--weights", nargs=3, type=float, metavar=("FUEL", "WORK", "TIME"))
    p.add_argument("--cap", type=float, help="Joint torque limit in N m, default 100000")
    p.add_argument("--rate", type=float, help="Joint velocity limit in deg/s, default 90")
    p.add_argument("--power-kw", type=float, default=None)
    a = p.parse_args()
    if a.workers < 1:
        p.error("Use at least one worker")
    if any(x is not None for x in (a.cap, a.rate, a.power_kw)):
        if a.weights is None:
            a.weights = (0.0, 0.0, 1.0)
    if a.replay and a.weights is not None:
        p.error("Replay uses the stored limits and weights. Omit --replay for a new optimization.")
    if a.out.resolve() == BASE.resolve() and (a.weights is not None or a.source != BASE / "search"):
        p.error("Choose a separate --out for custom results")
    if a.replay:
        plans = {k: read(a.out / (k + ".json"))["plan"] for k in read(a.out / "index.json")["cases"]}
    else:
        options = (
            dict(**COSTS, flat=FASTEST)
            if a.weights is None
            else dict(
                custom=replace(
                    FASTEST,
                    weights=Weights(*a.weights),
                    cap=FASTEST.cap if a.cap is None else a.cap,
                    rate=FASTEST.rate if a.rate is None else a.rate,
                    power_limit=None if a.power_kw is None else 1000.0 * a.power_kw,
                )
            )
        )
        proposals, schedules = rank(a.source, options, a.workers)
        plans = choose(proposals, schedules, a.weights is not None)
        if not plans:
            raise ValueError("No acceptable matching control sequence")
        a.out.mkdir(parents=True, exist_ok=True)
        save_csv(a.out / "predictions.csv", proposals)
    write_json(a.out / "index.json", dict(cases=list(plans)))
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        rows = list(pool.map(check, [(name, a.out, plan, a.verify) for name, plan in plans.items()]))
    save_csv(a.out / "summary.csv", rows)


if __name__ == "__main__":
    main()
