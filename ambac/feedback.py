"""Unknown payload study with discrete attitude feedback between maneuvers.

Only the MuJoCo plant knows the perturbed masses. The planner and computed
torque servo both use a second, nominal model. Each observed attitude error
can trigger another rest-to-rest movement. No state resets between moves.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace

import mujoco as mj
import numpy as np

from .experiment import RESULTS, save_csv
from .flight import fly
from .mission import Mission, Options, Weights
from .spatial import model, rotation
from .spatial_export import replay, standalone
from .verify_spatial import from_record, get_records

OUT = RESULTS / "feedback"
DWELL = 2.0
BANDWIDTH = 192.0
SLOWDOWN = 1.2
TOL = 0.001
LIMIT = 8
BODIES = ("arm_l", "forearm_l", "arm_r", "forearm_r", "leg_l", "shin_l", "leg_r", "shin_r")


def setup(deltas):
    plant = model()
    for body, delta in zip(BODIES, deltas, strict=True):
        i = plant.body(body).id
        plant.body_mass[i] *= 1 + delta
        plant.body_inertia[i] *= 1 + delta
    state = mj.MjData(plant)
    mj.mj_setConst(plant, state)
    mj.mj_resetData(plant, state)
    return plant, state


def correction(goal, start, method):
    """One nominal motion based solely on the measured orientation."""
    task = Mission(goal, start, Options(mode=method, weights=Weights(0, 0, 1)))
    # The unchanged nominal plant must pass the usual constraints too.
    return task.run(steps=1600).plan


def trial(job):
    record, deltas, label, method, steps = job
    actual, state = setup(deltas)
    nominal = model()
    initial = from_record(record)
    state.qpos[3:7] = initial.start
    mj.mj_fwdPosition(actual, state)
    start_com = state.subtree_com[1].copy()
    prefix = f"{label}_{initial.name}_{method}"
    story = label == "p10" and initial.name == "dry"
    weight = Weights()
    fuel = work = 0.0
    last = None
    rows, plans, items = [], [], []
    for iteration in range(LIMIT + 1):
        raw = (
            initial
            if not iteration
            else correction(rotation(initial.goal), rotation(state.qpos[3:7]), method)
        )
        p = replace(raw, name=f"{prefix}_{iteration}", duration=raw.duration * SLOWDOWN)
        run = fly(
            p,
            steps=steps,
            plant=actual,
            state=state,
            check=False,
            nominal_servo=nominal,
            bandwidth=BANDWIDTH,
            settling_steps=steps // 10,
            dwell=DWELL,
        )
        # Model mismatch allows a transient following error. Final tolerances
        # on pose, speeds, joint closure and drift are unchanged.
        run.validate(tracking_tol=0.1)
        a, s = run.data, run.stats
        if last is not None:
            np.testing.assert_array_equal(last, np.r_[a["qpos"][0], a["qvel"][0]])
        last = a["hold"][-1, 1:]
        np.testing.assert_array_equal(last, np.r_[state.qpos, state.qvel])
        drift = float(np.linalg.norm(a["com"] - start_com, axis=1).max())
        assert drift < 1e-4
        assert s["peak_jet_N"] < 1000.000001
        assert s["hold_omega_deg_s"] <= TOL and s["hold_joint_drift_deg"] <= TOL
        assert np.abs(np.rad2deg(state.qpos[7:])).max() <= TOL
        assert np.abs(np.rad2deg(state.qvel[6:])).max() <= TOL
        done = s["hold_error_deg"] <= TOL
        if iteration and method == "ambac":
            assert s["propellant_kg"] == 0.0 and s["peak_jet_N"] == 0.0
        fuel += s["propellant_kg"]
        work += s["positive_work_J"]
        until_stop = state.time - DWELL
        row = dict(
            task=prefix,
            segment=iteration,
            source=initial.name,
            correction=method,
            plant=label,
            arrival_s=until_stop,
            end_of_hold_s=state.time,
            motion_s=p.duration,
            settling_s=s["settling_s"],
            duration_s=s["duration_s"],
            propellant_kg=s["propellant_kg"],
            positive_work_J=s["positive_work_J"],
            total_propellant_kg=fuel,
            total_positive_work_J=work,
            total_loss=weight.loss(fuel, work, until_stop),
            max_com_drift_from_start_m=drift,
            **{
                k: s[k]
                for k in (
                    "mass_kg",
                    "attitude_error_deg",
                    "hold_error_deg",
                    "hold_omega_deg_s",
                    "hold_joint_drift_deg",
                    "final_joint_rate_deg_s",
                    "joint_closure_deg",
                    "tracking_error_deg",
                    "peak_torque_Nm",
                    "peak_jet_N",
                    "H_error_Nms",
                    "min_clearance_m",
                )
            },
            reached=done,
        )
        rows.append(row)
        plans.append(asdict(p))
        if story and (method == "ambac" or iteration):
            s.update(mode="ambac" if p.mount == "off" else "jets", closed=True, lock_bends=False)
            stage = (
                "初次机动"
                if not iteration
                else ("肢体修正" if method == "ambac" else "喷口修正") + f" {iteration}"
            )
            note = (
                f"左前臂加重 10%，控制器仍使用标称质量。断控 2 秒最大误差 {s['hold_error_deg']:.3g}°。"
                + ("本轮已达标。" if done else "已停转，尚未对准。")
            )
            item = replay(run, f"负载偏差 · {stage}", note)
            item.update(
                waypoint=iteration + 1,
                routeNext="" if done else f"{prefix}_{iteration + 1}",
                needsCorrection=not done,
            )
            items.append(item)
        if done:
            break
    detail = dict(
        task=prefix,
        mass_and_inertia_delta=dict(zip(BODIES, deltas, strict=True)),
        nominal_bandwidth_factor=BANDWIDTH,
        steps_per_cycle=steps,
        settling_steps=steps // 10,
        dwell_s=DWELL,
        plans=plans,
    )
    return rows, detail, items


def scenarios():
    for pct in (0, 1, -1, 5, -5, 10, -10):
        label = "nominal" if not pct else ("p" if pct > 0 else "m") + str(abs(pct))
        yield label, [0, pct / 100, 0, 0, 0, 0, 0, 0]
    rng = np.random.default_rng(20731)
    for i in range(8):
        yield f"random{i}", rng.uniform(-0.05, 0.05, len(BODIES)).tolist()


def evaluate(jobs=8, steps=1600, html=True):
    records = get_records()
    tasks = [
        (records[name], delta, label, method, steps)
        for label, delta in scenarios()
        for name in ("dry", "vector")
        for method in ("ambac", "jets")
    ]
    OUT.mkdir(parents=True, exist_ok=True)
    rows, summaries, plans, items = [], [], [], []
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        for history, detail, group in pool.map(trial, tasks):
            first, last = history[0], history[-1]
            s = dict(
                task=last["task"],
                plant=last["plant"],
                source=last["source"],
                correction=last["correction"],
                corrections=last["segment"],
                initial_error_deg=first["hold_error_deg"],
                final_error_deg=last["hold_error_deg"],
                final_omega_deg_s=last["hold_omega_deg_s"],
                time_to_stop_s=last["arrival_s"],
                extra_time_s=last["arrival_s"] - first["arrival_s"],
                extra_work_J=last["total_positive_work_J"] - first["total_positive_work_J"],
                extra_propellant_kg=last["total_propellant_kg"] - first["total_propellant_kg"],
                total_loss=last["total_loss"],
                reached=last["reached"],
            )
            summaries.append(s)
            print(
                f"{s['task']:<24} {s['corrections']}   {s['initial_error_deg']:.3g} → {s['final_error_deg']:.3g}°",
                flush=True,
            )
            rows += history
            plans.append(detail)
            items += group
    save_csv(OUT / "steps.csv", rows)
    save_csv(OUT / "summary.csv", summaries)
    (OUT / "plans.json").write_text(json.dumps(plans, indent=2, allow_nan=False) + "\n")
    (OUT / "replay.json").write_text(
        json.dumps(items, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    )
    if html:
        standalone(items, OUT / "index.html")
    n = sum(bool(s["reached"]) for s in summaries)
    print(f"{n}/{len(summaries)} matched full stopping criteria across {len(rows)} segments", flush=True)
    if n != len(summaries):
        raise AssertionError("Some feedback trials exceeded the correction budget")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--steps", type=int, default=1600)
    parser.add_argument("--no-html", dest="html", action="store_false")
    evaluate(**vars(parser.parse_args()))
