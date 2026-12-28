"""Follow the actual free states after jettison through the next attitude command."""

import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace

import mujoco as mj
import numpy as np

from .continuation import D, Transfer, arc_for, readiness
from .dynamics import MAX_THRUST
from .experiment import save_csv
from .flight import FlightController, fly
from .origin import Layout
from .origin_controls import MIXED
from .origin_study import BASE, write_json
from .release import experiment, minus_shield, separation_track
from .release_study import OUT
from .spatial import quaternion, rotation
from .spatial_export import orientation

SOURCES = {
    "coast": "brake",
    "correct": "brake",
    "early50": "dt-50",
    "late50": "dt+50",
    "light": "dm-300",
    "heavy": "dm+300",
}
DEST = OUT / "handover"


class CancelDrift(FlightController):
    """Reach zero COM speed while independently commanding the net moment."""

    def __init__(self, m, plan, steps, impulse):
        super().__init__(m, plan, steps)
        self.force = impulse / plan.duration
        self.jets.off = False

    def apply_jets(self, m, d, i):
        self.jets.resultant = self.force
        return super().apply_jets(m, d, i)


def replay(name, steps=1200):
    a = json.loads((OUT / (SOURCES[name] + ".json")).read_text())
    layout = Layout(**a["model"])
    run = experiment(
        np.deg2rad(a["command_deg_or_deg_s"]),
        incoming=a["incoming_deg_s"],
        T=a["stats"]["flight_s"],
        fraction=a["stats"]["release_s"] / a["stats"]["flight_s"],
        layout=layout,
        steps=steps,
        dwell=0.2,
    )
    h = run.handover
    if max(abs(h.hull.time - h.free.time), abs(h.hull.time - a["stats"]["flight_s"])) > 1e-7:
        raise AssertionError("Handover clock mismatch")
    task = Transfer(
        orientation(MIXED),
        rotation(h.hull.qpos[3:7]),
        h.hull.qpos[7:],
        layout=minus_shield(layout),
        plant=h.core,
        options=replace(BASE, multistart=False),
    )
    return task, run, layout


def design():
    task, _, _ = replay("coast")
    task.trial(direct=True)
    for a in (0.0, 0.3, 0.7, 1.0):
        task.trial(amplitude=a)
    if not task.candidates:
        task.search()
    for c in sorted(task.candidates, key=task.score)[:2]:
        if not c.plan.closed:
            task.trial(seed_keys=c.plan.keys, direct=c.plan.direct, n=40, iterations=48)
    for c in sorted(task.candidates, key=task.score):
        try:
            plan = task.dense(c).plan
            if plan.cycles == 1:
                task.verify(task.dense(c), steps=800)
                return plan
        except (ValueError, AssertionError):
            continue
    raise ValueError("No single transfer found")


def checkout(task, r, p, correction, steps):
    m, d = r.handover.core, r.handover.hull
    mj.mj_forward(m, d)
    mj.mj_subtreeVel(m, d)
    actual = d.subtree_linvel[1].copy()
    impulse = -m.body_mass.sum() * actual
    if np.max(np.abs(d.qvel[6:])) > 1e-6:
        raise ValueError("The preceding sweep must stop its joints")
    angular = task.start.inv().apply(d.subtree_angmom[1])
    # Retain the nominal shape. Recompute the momentum program from the
    # measured spin, the relative attitude, and the actual initial joints.
    q0 = task.q0
    k = np.array(p.keys).reshape(3, D)
    arc = arc_for(task.conn, q0, k, 640, p.direct, p.duty)
    for _ in range(12):
        p = replace(p, start=quaternion(task.start), q0=tuple(q0))
        driver = None
        if correction:
            a = arc.incoming(angular * p.duration).correction(task.relative)
            p = replace(p, spin=tuple(np.rad2deg(d.qvel[3:6])), moment=tuple(a))
            driver = CancelDrift(m, p, steps, impulse)
        state = mj.MjData(m)
        mj.mj_copyData(state, m, d)
        trial = fly(p, steps=steps, plant=m, state=state, controller=driver, check=False)
        s = trial.stats
        factor = max(s["peak_jet_N"] / MAX_THRUST, np.sqrt(s["requested_torque_Nm"] / 1e5))
        if factor <= 1.0:
            break
        p = replace(p, duration=p.duration * min(1.6, 1.015 * factor))
    else:
        raise ValueError("Unable to meet thrust and torque limits")
    trial.validate(closed=p.closed, inertial=False)
    expected = np.zeros(3) if correction else actual
    if np.linalg.norm(trial.data["com_vel"][-1] - expected) > 1e-6:
        raise AssertionError("Failed COM velocity goal")
    if max(s[k] for k in ("hold_error_deg", "hold_omega_deg_s", "hold_joint_drift_deg")) > 0.001:
        raise AssertionError("Missed attitude goal")
    mj.mj_copyData(d, m, state)
    return trial


def trace_plate(h, layout, trial):
    m, d = h.plate, h.free
    a = trial.data
    times = np.r_[a["t"], a["t"][-1] + a["hold"][1:, 0]]
    hull = np.vstack([a["qpos"], a["hold"][1:, 1 : h.core.nq + 1]])
    plate = [d.qpos.copy()]
    for dt in np.diff(times):
        count = max(1, int(np.ceil(dt / 0.003)))
        m.opt.timestep = dt / count
        mj.mj_step(m, d, nstep=count)
        plate.append(d.qpos.copy())
    if abs(d.time - h.hull.time) > 1e-6:
        raise AssertionError("Coast time mismatch")
    gap = separation_track(layout, hull, plate)
    if min(gap) <= 0:
        raise AssertionError("Shield strike")
    return times, hull, np.array(plate), gap


def evaluate(job):
    name, plan = job
    task, release, layout = replay(name)
    r = checkout(task, release, replace(plan, name=name), name != "coast", 2000)
    t, h, b, gap = trace_plate(release.handover, layout, r)
    a, s = r.data, r.stats
    ready = readiness(task.conn, a["qpos"][-1, 7:])
    if ready["slack_fraction"] < 0.09999:
        raise AssertionError("Insufficient joint margin")
    stats = dict(
        name=name,
        source=SOURCES[name],
        throw_s=release.stats["flight_s"],
        transfer_s=s["duration_s"],
        total_s=release.stats["flight_s"] + s["duration_s"],
        propellant_kg=s["propellant_kg"],
        positive_work_J=s["positive_work_J"] + release.stats["positive_work_J"],
        start_omega_deg_s=release.stats["final_omega_deg_s"],
        hold_error_deg=s["hold_error_deg"],
        hold_omega_deg_s=s["hold_omega_deg_s"],
        start_drift_m_s=release.stats["drift_m_s"],
        end_drift_m_s=s["final_com_speed_m_s"],
        deviation_m=s["max_com_drift_m"],
        peak_jet_N=s["peak_jet_N"],
        peak_Nm=s["requested_torque_Nm"],
        plate_gap_transfer_m=gap.min(),
        plate_gap_end_m=gap[-1],
        self_gap_m=s["min_clearance_m"],
        H_error_Nms=s["H_error_Nms"],
        P_error_Ns=s["P_error_Ns"],
        **ready,
    )
    write_json(
        DEST / (name + ".json"), dict(stats=stats, plan=asdict(r.plan), throw=release.stats, transfer=s)
    )
    idx = np.r_[np.arange(0, len(a["t"]) - 1, 4), np.arange(len(a["t"]) - 1, len(t))]
    np.savez_compressed(
        DEST / (name + ".npz"),
        t=t[idx],
        hull=h[idx],
        plate=b[idx],
        gap=gap[idx],
        hull_v=np.vstack([a["qvel"], a["hold"][1:, task.conn.m.nq + 1 :]])[idx],
        power=a["power"][::4],
        **{
            key: a[key][::4]
            for key in ("jet_position", "jet_force", "integral", "com", "com_vel", "qvel", "H")
        },
    )
    return stats


def main():
    DEST.mkdir(parents=True, exist_ok=True)
    plan = design()
    with ProcessPoolExecutor(max_workers=6) as pool:
        rows = list(pool.map(evaluate, [(k, plan) for k in SOURCES]))
    save_csv(DEST / "summary.csv", rows)
    for r in rows:
        print(
            r["name"],
            *(
                round(r[k], 6)
                for k in (
                    "total_s",
                    "propellant_kg",
                    "peak_jet_N",
                    "end_drift_m_s",
                    "plate_gap_transfer_m",
                )
            ),
        )


if __name__ == "__main__":
    main()
