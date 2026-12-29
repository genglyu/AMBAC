"""Measured-state feedback study on five rigid-body families.

For each run, compute commands from the measured state at 25 Hz. An independent
second simulation recomputes the feedback at half the integration step, with
the same cutoff time. Failed probes are included in the denominator.
"""

import argparse
import json
import platform
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .common import D2R
from .condition import assemble
from .controller import Request
from .design_data import ORDER
from .feedback import Feedback
from .feedback_flight import predict, rollout
from .flight import PERIOD
from .mobility import table
from .post_fault import limbs
from .recovery import CASES, OUT, V, W

FOLDER = OUT / "feedback"


def destination(contact):
    return FOLDER if contact == "allow" else OUT / "avoid"


SEED = 20261227
EVENT = 1.60
TIMEOUT = 45.0


@dataclass
class Trial:
    name: str
    group: str
    fault: str
    job: dict
    events: dict
    rejected_poses: int = 0
    contact: str = "allow"
    main_delay_s: float = 0.0


def hit(key, case):
    return dict(
        state=dict(
            vehicle=key,
            limbs=limbs(key, case),
            attitude_zyx_deg=[20, -15, 10],
            omega_body_deg_s=(W / D2R).tolist(),
            velocity_m_s=V.tolist(),
        )
    )


def moving(key, case):
    job = hit(key, case)
    c = assemble(key)
    j = dict(
        elbow_r=dict(angle_deg=c.joints["elbow_r"]["angle_deg"] + 12, rate_deg_s=16, effort_scale=0.55)
    )
    if key in ("rx78", "zaku"):
        j["knee_r"] = dict(angle_deg=46, rate_deg_s=-15)
    elif key == "oggo":
        j["drum_pitch_r"] = dict(angle_deg=-10, rate_deg_s=9)
    else:
        j["pitch_r"] = dict(angle_deg=14, rate_deg_s=-11)
    job["state"]["joints"] = j
    return job


def aligned(key):
    """Drift opposite the nominal mean main thrust axis. No initial rotation."""
    c = assemble(key)
    r = c.vehicle("native")
    axis = r.at(c.q).n[r.main].mean(0)
    return dict(state=dict(vehicle=key, velocity_m_s=(-8 * axis / np.linalg.norm(axis)).tolist()))


def typical():
    for key, case in CASES:
        yield Trial(key + "_" + case, "matched", case, hit(key, case), {})
    for key in ORDER:
        for case in ("intact", "lost"):
            yield Trial(key + "_" + case + "_moving", "moving", case, moving(key, case), {})
        for supply in ("rcs", "native"):
            job = aligned(key)
            job["options"] = dict(supply=supply)
            yield Trial(key + "_drift_" + supply, "drift", "intact", job, {})


def disrupt(job):
    """Fail a valve actually firing in the corresponding fault-free run."""
    data = json.loads((destination(job.contact) / job.name / "feedback.json").read_text())
    with np.load(destination(job.contact) / job.name / "flight.npz") as record:
        at = int(np.argmin(abs(record["t"] - EVENT)))
        valve = int(np.argmax(record["u"][at]))
        if record["u"][at, valve] < 1.0:
            raise ArithmeticError("Expected a loaded valve at failure time")
    return Trial(
        job.name + "_valve", "failure", job.fault, job.job, {EVENT: [data["port_names"][valve]]}
    )


def random_probe(key, i):
    """Distinct deterministic streams, independent of worker count and order.

    Draw once, except for initial angles already in mechanical self-contact.
    Record every geometric rejection. No post-launch failure is resampled.
    """
    rng = np.random.default_rng(np.random.SeedSequence([SEED, ORDER.index(key), i]))
    case = ("intact", "latched", "lost", "leg" if key in ("rx78", "zaku") else "intact")[i % 4]
    state = dict(vehicle=key, limbs=limbs(key, case))
    c = assemble(key, limbs=state["limbs"])
    for _reject in range(100):
        angles = c.q / D2R + rng.uniform(-3, 3, len(c.table))
        try:
            c.plant.clearance([angles * D2R])
        except ArithmeticError as exc:
            if "Contact" not in str(exc):
                raise
        else:
            break
    else:
        raise ArithmeticError("No valid initial posture")
    state["joints"] = {
        j.name: dict(
            angle_deg=float(a),
            rate_deg_s=float(rng.uniform(-12, 12)),
            effort_scale=float(rng.uniform(0.60, 1.0)),
            speed_scale=float(rng.uniform(0.75, 1.0)),
        )
        for j, a in zip(c.table, angles, strict=True)
    }

    def direction():
        z = rng.normal(size=3)
        return z / np.linalg.norm(z)

    R = Rotation.random(rng=rng)
    target = R * Rotation.from_rotvec(direction() * rng.uniform(0, np.pi))
    cruise = rng.uniform(-2, 2, 3)
    state.update(
        attitude_wxyz=R.as_quat(scalar_first=True).tolist(),
        com_m=rng.uniform(-40, 40, 3).tolist(),
        omega_body_deg_s=(direction() * rng.uniform(0, 18)).tolist(),
        velocity_m_s=(cruise + direction() * rng.uniform(0, 4)).tolist(),
    )
    goal = dict(attitude_wxyz=target.as_quat(scalar_first=True).tolist(), velocity_m_s=cruise.tolist())
    rig = c.vehicle("rcs", q=angles * D2R)
    possible = [name for name, enabled in zip(rig.names, rig.usable, strict=True) if enabled]
    events = {EVENT: [str(rng.choice(possible))]} if i % 2 else {}
    return Trial(f"{key}_probe_{i:03d}", "probe", case, dict(state=state, goal=goal), events, _reject)


FIELDS = (
    "cutoff_s",
    "fuel_kg",
    "work_kJ",
    "score",
    "peak_offset_m",
    "peak_spin_deg_s",
    "min_margin",
    "joint_excursion_deg",
    "torque_frac",
    "speed_frac",
    "jet_frac",
    "target_error_deg",
    "hold_rate_deg_s",
    "hold_speed_m_s",
    "hold_position_m",
    "joint_drift_deg",
    "P_error_Ns",
    "H_error_Nms",
    "energy_error_J",
    "ticks",
    "median_ms",
    "p95_ms",
    "p99_ms",
    "worst_ms",
    "over_period",
)


def trial(t, *, root=None, save_series=None, timeout=TIMEOUT):
    folder = (root if root is not None else destination(t.contact)) / t.name
    folder.mkdir(exist_ok=True, parents=True)
    t.job.setdefault("options", {})["self_contact"] = t.contact
    write(folder / "input.json", t.job)
    write(folder / "disable.json", t.events)
    req = Request.parse(t.job)
    row = dict(
        id=t.name,
        group=t.group,
        key=req.craft.name,
        case=t.fault,
        initial_contacts=t.rejected_poses,
        angle_deg=float((req.attitude.inv() * req.target).magnitude() / D2R),
        omega_deg_s=float(np.linalg.norm(req.omega) / D2R),
        speed_m_s=float(np.linalg.norm(req.velocity - req.cruise)),
        supply=req.supply,
        self_contact=req.self_contact,
        valve=next(iter(t.events.values()), [""])[0],
    )
    phase = "primary"
    try:
        a = rollout(t.job, disable=t.events, main_delay_s=t.main_delay_s, timeout=timeout)
        for k in FIELDS:
            row[k] = a.report[k]
        contact = a.report["contact"] or {}
        row.update(
            normal_Ns=contact.get("normal_Ns", 0.0),
            episodes=contact.get("count", 0),
            depth_m=contact.get("max_depth_m", 0.0),
            contact_work_J=contact.get("work_J", 0.0),
        )
        row["main_kg"] = a.report["fuel_by_group"].get("main", 0.0)
        row["peak_attitude_error_deg"] = float(a.series["error"].max())
        phase = "refinement"
        b = predict(
            t.job,
            disable=t.events,
            main_delay_s=t.main_delay_s,
            timeout=timeout,
            resolution=2,
            cut_at=row["cutoff_s"],
        )
        row.update(
            half_normal_Ns=(b.report["contact"] or {}).get("normal_Ns", 0.0),
            half_episodes=(b.report["contact"] or {}).get("count", 0),
            half_error_deg=b.report["target_error_deg"],
            half_speed_m_s=b.report["hold_speed_m_s"],
            half_H_error_Nms=b.report["H_error_Nms"],
            half_P_error_Ns=b.report["P_error_Ns"],
            half_spin_deg_s=b.report["hold_rate_deg_s"],
            half_drift_deg=b.report["joint_drift_deg"],
            half_fuel_kg=b.report["fuel_kg"],
            half_work_kJ=b.report["work_kJ"],
            delta_fuel_kg=abs(a.report["fuel_kg"] - b.report["fuel_kg"]),
            delta_work_kJ=abs(a.report["work_kJ"] - b.report["work_kJ"]),
            delta_com_m=float(np.linalg.norm(a.series["com"][-1] - b.series["com"][-1])),
            delta_joint_deg=float(
                np.max(abs(a.series["qpos"][-1, 7:] - b.series["qpos"][-1, 7:]), initial=0) / D2R
            ),
        )
        if not np.allclose(a.series["qvel"][0], b.series["qvel"][0], rtol=0, atol=1e-12):
            raise AssertionError("Initial velocity changed")
        if not (save_series if save_series is not None else t.group != "probe"):
            write(folder / "feedback.json", a.report)
        else:
            a.save(folder)
        write(folder / "refined.json", b.report)
        row.update(passed=True, reason="")
    except (ArithmeticError, ValueError) as exc:
        row.update(passed=False, reason=f"{phase}: {exc}"[:280])
    write(folder / "status.json", row)
    print(t.name, row["passed"], round(row.get("cutoff_s", 0), 2), row["reason"], flush=True)
    return row


def write_rows(label, rows, folder):
    write(folder / f"{label}.json", rows)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    table(folder / f"{label}.csv", rows, keys=keys)


def bench(repeats=2, *, root=FOLDER, cases=None):
    """Replay stored measurements in a single process, excluding setup and I/O."""
    rows = json.loads((root / "standard.json").read_text()) if cases is None else cases
    times = []
    for row in rows:
        if row["group"] != "matched" or not row["passed"]:
            continue
        folder = root / row["id"]
        job = json.loads((folder / "input.json").read_text())
        with np.load(folder / "flight.npz") as z:
            pose = z["qpos"][::4]
            rates = z["qvel"][::4]
            velocity = z["velocity"][::4]
            desired = z["u"][::4]
        touch = json.loads((folder / "feedback.json").read_text()).get("touch_history", {})
        ctrl = Feedback(job)
        for run in range(repeats):
            for i in range(row["ticks"]):
                command = ctrl.step(
                    pose[i, 7:],
                    rates[i, 6:],
                    Rotation.from_quat(pose[i, 3:7], scalar_first=True),
                    rates[i, 3:6],
                    velocity[i] + ctrl.req.cruise,
                    touches=touch.get(str(i), ()),
                )
                if not np.allclose(command.levels, desired[i], atol=2e-5, rtol=1e-7):
                    raise AssertionError(f"Feedback replay mismatch {row['id']} tick {i}")
                times.append(dict(id=row["id"], iteration=run, tick=i, ms=command.ms))
    table(root / "replay.csv", times)
    duration = np.array([r["ms"] for r in times])
    result = dict(
        calls=len(times),
        period_ms=PERIOD * 1000,
        over_period=int((duration > PERIOD * 1000).sum()),
        percentiles_ms={str(k): float(np.percentile(duration, k)) for k in (50, 95, 99, 100)},
        cpu=platform.processor() or platform.machine(),
        python=platform.python_version(),
        repetitions=repeats,
        case_count=len({t["id"] for t in times}),
    )
    write(root / "timing.json", result)
    print(result)


def run(group="all", workers=8, count=20, contact="allow"):
    folder = destination(contact)
    folder.mkdir(exist_ok=True, parents=True)

    def configure(items):
        for case in items:
            case.contact = contact
        return items

    if group != "timing":
        with ProcessPoolExecutor(workers) as pool:
            if group in ("standard", "all"):
                typical_jobs = configure(list(typical()))
                rows = list(pool.map(trial, typical_jobs))
                faults = [
                    disrupt(t)
                    for t, r in zip(typical_jobs, rows, strict=True)
                    if t.group == "moving" and r["passed"]
                ]
                rows.extend(pool.map(trial, configure(faults)))
                write_rows("standard", rows, folder)
            if group in ("probe", "all"):
                probes = [random_probe(k, i) for i in range(count) for k in ORDER]
                write_rows("probe", list(pool.map(trial, configure(probes))), folder)
    if group in ("all", "timing"):
        bench(root=folder)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--group", choices=("all", "standard", "probe", "timing"), default="all")
    cli.add_argument("--contact", choices=("allow", "avoid"), default="allow")
    cli.add_argument("--workers", type=int, default=8)
    cli.add_argument("--count", type=int, default=20, help="random cases per vehicle")
    run(**vars(cli.parse_args()))
