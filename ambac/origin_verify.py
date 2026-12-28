"""Reintegrate the archived 16-axis controls, then bound shell clearance in unit time."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import mujoco as mj
import numpy as np

from .branches import AXES, CARRIERS
from .continuation import shape_spline
from .experiment import save_csv
from .origin_controls import DEST
from .origin_study import CASES, initial_state, restore, write_json
from .simulate import clearance
from .spatial import rotation


def speed_limit(m, plan):
    """Bound every shell point's speed in trunk coordinates per unit phase."""
    controls = np.asarray(plan.keys).reshape(-1, m.nu)
    delta = controls - plan.q0
    if plan.direct:
        speed = 1.875 * np.abs(delta[-1])
    else:
        # Second derivative is a convex combination of spline control points.
        # Every point is within 1/(2*n) of a checked velocity.
        acc = np.max(np.abs(shape_spline(len(controls)).derivative(2).c @ delta), axis=0)
        n = 400
        speed = np.max(np.abs(plan.trajectory(n)[1]), axis=0) + acc / (2 * n)
    return shell_speed(m, speed)


def shell_speed(m, speed):
    if np.max(np.abs(m.jnt_pos[1:])) > 1e-10:
        raise ValueError("Bound assumes the hinge group is at the link origin")
    bound = 0.0
    for g in range(m.ngeom):
        body = m.geom_bodyid[g]
        radius = np.linalg.norm(m.geom_pos[g]) + m.geom_rbound[g]
        v = 0.0
        while body > 1:
            j = m.body_jntadr[body] - 1
            v += radius * speed[j : j + m.body_jntnum[body]].sum()
            radius += np.linalg.norm(m.body_pos[body])
            body = m.body_parentid[body]
        bound = max(bound, v)
    return bound


def bound_gap(m, plan, near):
    """Continuous lower bound for the commanded motion, separate from RK samples."""
    k = np.asarray(plan.keys).reshape(-1, m.nu)
    points = np.vstack([plan.q0, k])
    lo, hi = m.jnt_range[1:].T
    if np.any(points < lo - 1e-6) or np.any(points > hi + 1e-6):
        raise AssertionError("Joint path outside convex hull of limits")
    if near <= 0 or not np.isfinite(near):
        raise ValueError("Positive separation required for the clearance bound")
    v = speed_limit(m, plan)
    n = max(60, int(np.ceil(1.5 * v / near)))
    for _ in range(5):
        q = np.broadcast_to(m.qpos0, (n + 1, m.nq)).copy()
        q[:, 7:] = plan.trajectory(n)[0]
        gap, contact = clearance(m, q, 1, witness=True)
        # At most half a sample to the nearest grid point for each of two shells.
        if gap > v / n:
            break
        n *= 2
    else:
        raise AssertionError("Intersample clearance not resolved")
    _, a, b = contact
    return dict(
        samples=n + 1,
        speed_bound_m=v,
        command_min_m=gap,
        gap_lower_m=gap - v / n,
        closest_a=m.geom(a).name,
        closest_b=m.geom(b).name,
    )


def check(item):
    folder, name, parent, n = item
    rec = json.loads((DEST / folder / (name + ".json")).read_text())
    task, c = restore(rec)
    m = task.conn.m
    d = initial_state(task)
    if parent:
        state = np.load(DEST / "branches" / (parent + ".npy"))
        mj.mj_setState(m, d, state, mj.mjtState.mjSTATE_INTEGRATION)
    elapsed = d.time
    r = task.verify(c, name, steps=n, state=d)
    s = r.stats
    old = rec["stats"]
    if abs(d.time - elapsed - s["duration_s"] - s["hold_s"]) > 1e-7:
        raise AssertionError("Time discontinuity")
    h = r.data["hold"]
    diff = (rotation(r.plan.start).inv() * rotation(r.data["qpos"][0, 3:7])).magnitude()
    if diff > 1e-6 or np.max(np.abs(h[-1, 1 : m.nq + 1] - d.qpos)) > 1e-7:
        raise AssertionError("Broken state chain")
    metrics = (
        "hold_error_deg",
        "hold_omega_deg_s",
        "hold_joint_drift_deg",
        "min_clearance_m",
        "tracking_error_deg",
        "P_error_Ns",
        "H_error_Nms",
        "energy_error_J",
        "momentum_rel",
        "linear_impulse_rel",
        "energy_rel",
        "max_com_drift_m",
        "stage_peak_power_W",
        "requested_torque_Nm",
        "peak_rate_deg_s",
    )
    row = dict(
        name=name,
        family=folder,
        steps_per_cycle=n,
        cycles=r.plan.cycles,
        **{k: s[k] for k in metrics},
        work_difference_J=abs(s["positive_work_J"] - old["positive_work_J"]),
        fuel_difference_kg=abs(s["propellant_kg"] - old["propellant_kg"]),
        **bound_gap(m, r.plan, s["min_clearance_m"]),
    )
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=12)
    args = p.parse_args()
    jobs = [("plans", name, None, 4000) for name in CASES]
    jobs.extend(("branches", name + "_" + axis, name, 2800) for name in CARRIERS for axis in AXES)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(check, jobs))
    save_csv(DEST / "verification.csv", rows)
    info = dict(flights=len(CASES), branches=len(rows) - len(CASES))
    for key in (
        "hold_error_deg",
        "hold_omega_deg_s",
        "hold_joint_drift_deg",
        "tracking_error_deg",
        "momentum_rel",
        "linear_impulse_rel",
        "energy_rel",
        "max_com_drift_m",
        "work_difference_J",
        "fuel_difference_kg",
    ):
        info[key] = max(r[key] for r in rows)
    for key in ("min_clearance_m", "gap_lower_m"):
        info[key] = min(r[key] for r in rows)
    write_json(DEST / "verification.json", info)
    print(info)


if __name__ == "__main__":
    main()
