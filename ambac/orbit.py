"""Repeat two distinct stopped postures with the same physical state."""

from dataclasses import replace

import mujoco as mj
import numpy as np

from .continuation import Transfer
from .experiment import save_csv
from .origin import READY, dexterous
from .origin_controls import DEST
from .origin_study import BASE, record, save_trace, write_json
from .spatial import quaternion, rotation
from .spatial_export import orientation

OUT = DEST / "orbit"
ANGLE = 22.5


def attitude(n):
    return orientation([n * ANGLE, 0.0, 0.0])


def plan():
    o = replace(BASE, refine=58, multistart=False)
    first = Transfer(attitude(1), options=o, reserve=0.15, bias=0.5)
    a = first.trial(direct=True)
    if a is None:
        raise ValueError("First posture not found")
    state = mj.MjData(first.conn.m)
    state.qpos[7:] = READY
    first.run(steps=1200, state=state)
    # The second sweep deliberately differs from the reverse of the first one.
    second = Transfer(
        attitude(2),
        rotation(state.qpos[3:7]),
        state.qpos[7:],
        options=o,
        reserve=0.15,
        plant=first.conn.m,
    )
    for amp in (1.0, 0.74, 0.95, 1.15):
        second.trial(finish=READY, amplitude=amp)
    if not second.candidates:
        raise ValueError("No positive-yaw return path")
    best = min(second.candidates, key=second.score)
    second.trial(seed_keys=best.plan.keys, finish=READY, n=40, iterations=50)
    b = min(second.candidates, key=second.score)
    return o, [first.dense(a), second.dense(b)]


def circuit(options, candidates, steps=1800, dwell=2.0):
    m = dexterous()
    d = mj.MjData(m)
    d.qpos[7:] = READY
    t0 = d.time
    start_pose = d.qpos.copy()
    rows = []
    first_pair = []
    stitched = []
    for i in range(16):
        c = candidates[i % 2]
        start, goal = attitude(i), attitude(i + 1)
        p = replace(c.plan, goal=quaternion(goal), start=quaternion(start))
        z = Transfer(goal, start, p.q0, options=options, reserve=0.15, plant=m)
        t = d.time
        r = z.verify(replace(c, plan=p), f"stop_{i + 1:02d}", steps, dwell, state=d)
        # Include full solved states at each stop, with the unpowered interval.
        from .origin_data import accumulate, motion

        stitched = accumulate(stitched, motion(r.data, m, count=96))
        if i < 2:
            first_pair.append(record(z, r))
            save_trace(OUT / f"phase_{i + 1}.npz", r)
        if abs(d.time - t - p.duration - dwell) > 1e-8:
            raise AssertionError("Time discontinuity")
        s = r.stats
        rows.append(
            dict(
                stop=i + 1,
                goal_yaw_deg=(i + 1) * ANGLE,
                start_s=t,
                cutoff_s=t + p.duration,
                coast_end_s=d.time,
                phase=1 + i % 2,
                **s,
            )
        )
        print(
            i + 1,
            f"{p.duration:.4f} s, {s['hold_error_deg']:.4g} deg, {s['final_joint_rate_deg_s']:.2g} deg/s",
        )
    err = np.linalg.norm(d.qpos[:3] - start_pose[:3])
    closure = np.rad2deg(np.max(np.abs(d.qpos[7:] - READY)))
    angle = np.rad2deg(rotation(d.qpos[3:7]).magnitude())
    if err > 1e-3 or max(closure, angle) > 0.001:
        raise AssertionError(f"Circuit drift {err, closure, angle}")
    stats = dict(
        stops=len(rows),
        elapsed_s=d.time - t0,
        active_s=sum(r["duration_s"] for r in rows),
        positive_work_J=sum(r["positive_work_J"] for r in rows),
        propellant_kg=sum(r["propellant_kg"] for r in rows),
        max_hold_error_deg=max(r["hold_error_deg"] for r in rows),
        max_hold_rate_deg_s=max(r["hold_omega_deg_s"] for r in rows),
        max_final_joint_rate_deg_s=max(r["final_joint_rate_deg_s"] for r in rows),
        min_slack_fraction=min(r["slack_fraction"] for r in rows),
        min_gap_m=min(r["min_clearance_m"] for r in rows),
        closure_deg=closure,
        base_displacement_m=err,
        final_error_deg=angle,
    )
    save_csv(OUT / "stops.csv", rows)
    np.savez_compressed(OUT / "trajectory.npz", frames=np.asarray(stitched))
    write_json(OUT / "circle.json", dict(pair=first_pair, stats=stats))
    return stats


def main():
    OUT.mkdir(exist_ok=True, parents=True)
    print(circuit(*plan()))


if __name__ == "__main__":
    main()
