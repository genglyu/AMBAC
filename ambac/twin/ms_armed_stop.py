"""Fly on from the measured post-throw state, retaining the right-hand item.

Re-integrate the detached plate from the split to the end of the feedback
flight.  It is an independent obstacle for the exhaust and the carrier.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

from .build import write
from .common import D2R
from .condition import assemble
from .feedback_flight import rollout
from .ms_armed import ITEMS, OUT, Trial
from .ms_armed_mesh import Survey
from .ms_inputs import UNPACKED
from .ms_trials import read
from .ms_trim import FLIGHT
from .payload import free_plate
from .state_study import write_rows

OBSTRUCTED = ("shoulder_aft_l", "shoulder_fore_l", "rcs_outside_l")
CORRECTIONS_MS = (-20, -2, 2, 20)


def propagate(folder, plate, packet, elapsed, t):
    """Finish the initial 2 ms coast, then take integration steps up to 1 ms."""
    m = free_plate(plate, folder)
    d = mj.MjData(m)
    d.qpos[:] = np.r_[packet["com_m"], packet["attitude_wxyz"]]
    d.qvel[:] = np.r_[packet["velocity_m_s"], np.asarray(packet["omega_body_deg_s"]) * D2R]
    m.opt.timestep = 0.002
    n = round(elapsed / m.opt.timestep)
    np.testing.assert_allclose(n * m.opt.timestep, elapsed, atol=1.0e-10)
    if n:
        mj.mj_step(m, d, nstep=n)
    dt = t[1] - t[0]
    sub = round(dt / 0.001)
    np.testing.assert_allclose(t, np.arange(len(t)) * (sub * 0.001), atol=1.0e-10)
    m.opt.timestep = 0.001
    y = np.empty((len(t), 7))
    v = np.empty((len(t), 6))
    for i in range(len(t)):
        if i:
            mj.mj_step(m, d, nstep=sub)
        y[i] = d.qpos
        v[i] = d.qvel
    if np.any(d.warning.number):
        raise ArithmeticError("Free shield simulation warning")
    np.testing.assert_allclose(y[:, :3], y[0, :3] + t[:, None] * v[0, :3], atol=1.0e-8)
    return y, v


def evaluate(task):
    root, folder, action, source = task
    folder.mkdir(parents=True, exist_ok=True)
    primary = read(root / "result.json")
    if not primary["numerical_pass"] or not primary["surface"]["clear"]:
        raise ValueError("Do not propagate a collision as a free flight")
    spec = Trial(**primary["config"])
    released = read(root / "event.json")["shield"]
    initial = read(root / "final_state.json")
    elapsed = primary["total_s"] - primary["release_s"]
    return feedback(root, folder, source, spec, initial, released, elapsed, action)


def feedback(root, folder, source, spec, initial, released, elapsed, action):
    """Restart from the recorded pair, including a post-contact handoff."""
    folder.mkdir(parents=True, exist_ok=True)
    if "left_shield_kg" in initial or initial["right_hand"] != spec.hand:
        raise ValueError("Wrong post-release payload")
    armed = assemble(spec.profile, physical=True, right_hand=spec.hand, left_shield_kg=spec.shield_kg)
    survey = Survey(source, spec.item, armed, armed.vehicle("native"))
    plate = armed.plant.parts["fore_l"][-1]
    goal = [0.0, -spec.speed, 0.0] if action.startswith("correct") else [0.0] * 3
    if action != "all":
        blocked = FLIGHT["rx78"][2] + ([] if action.endswith("unprotected") else list(OBSTRUCTED))
        initial = dict(initial, ports={**initial.get("ports", {}), **dict.fromkeys(blocked, 0.0)})
    job = dict(
        state=initial,
        goal=dict(velocity_m_s=goal, attitude_wxyz=[1.0, 0.0, 0.0, 0.0]),
        options=dict(supply="native", vectoring="main", self_contact="allow"),
    )
    write(folder / "input.json", job)
    rows = []
    for n, filename in enumerate(["result.json", "refined.json"], 1):
        f = rollout(job, resolution=n)
        z, row = f.series, f.report
        if row["next_state"]["right_hand"] != spec.hand:
            raise ValueError("Weapon loss")
        z["shield"], z["twist"] = propagate(folder, plate, released, elapsed, z["t"])
        if (root / "flight.npz").is_file():
            with np.load(root / "flight.npz") as before:
                for k in ("qpos", "qvel", "shield", "twist"):
                    np.testing.assert_allclose(z[k][0], before[k][-1], rtol=1.0e-9, atol=1.0e-8)
        row["surface"] = survey.check(z, row, steering=row["gimbal"]["ids"])
        row["strict_pass"] = row["passed"] and row["surface"]["clear"]
        if n == 1:
            np.savez_compressed(folder / "flight.npz", **z)
            write(folder / "final_state.json", row["next_state"])
        write(folder / filename, row)
        rows.append(row)
    a, b = rows
    result = dict(
        item=spec.item,
        mode=spec.mode,
        offset_ms=spec.offset_ms,
        action=action,
        coarse_pass=a["strict_pass"],
        refined_pass=b["strict_pass"],
        hits=" ".join(
            sorted(set(a["surface"]["exhaust"]["hits"]) | set(b["surface"]["exhaust"]["hits"]))
        ),
        min_shield_gap_m=min(r["surface"]["min_gap_m"] for r in rows),
        fuel_kg=b["fuel_kg"],
        coarse_fuel_kg=a["fuel_kg"],
        cutoff_s=b["cutoff_s"],
        hold_rate_deg_s=b["hold_rate_deg_s"],
        target_error_deg=b["target_error_deg"],
        error_m_s=b["hold_speed_m_s"],
        final_speed_m_s=float(np.linalg.norm(b["next_state"]["velocity_m_s"])),
    )
    print(folder.name, result["refined_pass"], round(result["fuel_kg"], 5), result["hits"], flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, default=UNPACKED)
    parser.add_argument("--study", type=Path, default=OUT)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--unprotected", action="store_true")
    opt = parser.parse_args()
    base = opt.study
    dest = base / ("unprotected" if opt.unprotected else "stop")
    jobs = [(base / k / m, dest / (k + "_" + m), "stop") for k in ITEMS for m in ("throw", "gentle")]
    if opt.unprotected:
        jobs.append((base / "rifle" / "throw", dest / "unmasked", "all"))
    for offset in CORRECTIONS_MS:
        tag = f"offset{offset:+04d}"
        jobs.append((base / "timing" / tag, dest / tag, "correct"))
    if opt.unprotected:
        jobs = [(p, d, a + "_unprotected" if a != "all" else a) for p, d, a in jobs]
    with ProcessPoolExecutor(opt.workers) as pool:
        rows = list(pool.map(evaluate, [(*j, opt.archive) for j in jobs]))
    write_rows("summary", rows, dest)
    if not opt.unprotected and any(
        not (r["coarse_pass"] and r["refined_pass"]) for r in rows if r["action"] != "all"
    ):
        raise SystemExit("Inspect exhaust interactions during braking")


if __name__ == "__main__":
    main()
