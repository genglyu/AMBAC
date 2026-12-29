"""Continuous waypoint trials. Keep one MuJoCo state, even during holds."""

import json
from pathlib import Path

import mujoco as mj
import numpy as np

from .experiment import RESULTS, save_csv
from .mission import Mission, Options
from .spatial import model, quaternion, rotation
from .spatial_export import NAMES, orientation, replay, standalone, write_record
from .twin.control.articulated import execute

DEFAULT = [(17.0, -21.0, 33.0), (53.0, 90.0, 42.0), (0.0, 0.0, 180.0), (0.0, 0.0, 0.0)]


def route(
    goals=DEFAULT,
    start=(0.0, 0.0, 0.0),
    options=None,
    out=RESULTS / "route",
    steps=2400,
    dwell=2.0,
    html=True,
    *,
    supervision=None,
):
    options = Options() if options is None else options
    if not options.reset:
        raise ValueError("连续模式要求每段复位")
    if not goals:
        raise ValueError("至少指定一个目标")
    out = Path(out)
    if out.resolve() == RESULTS.parent:
        raise ValueError("请为线路选择单独的输出目录")
    out.mkdir(exist_ok=True, parents=True)
    m = model(cap=options.cap)
    d = mj.MjData(m)
    d.qpos[3:7] = quaternion(orientation(start))
    mj.mj_fwdKinematics(m, d)
    com0 = d.subtree_com[m.body("trunk").id].copy()
    items = []
    rows = []
    records = []
    last = None
    previous = None
    for i, angles in enumerate(goals):
        name = f"waypoint{i + 1}"
        t0 = d.time
        mission = Mission(orientation(angles), rotation(d.qpos[3:7]), options)
        # Screen on a separate copy before committing to the current live state.
        selected = mission.run(name, steps=steps, dwell=dwell)
        run, session = execute(
            mission, selected, steps, dwell, plant=m, state=d, previous=previous, supervision=supervision
        )
        previous = session.journal.manifest["run"]
        a, s = run.data, run.stats
        initial = np.r_[a["qpos"][0], a["qvel"][0]]
        if last is not None:
            np.testing.assert_array_equal(initial, last)
        last = a["hold"][-1, 1:]
        np.testing.assert_array_equal(last, np.r_[d.qpos, d.qvel])
        assert abs(d.time - t0 - s["duration_s"] - dwell) < 1.0e-7
        error = np.linalg.norm(a["com"] - com0, axis=1).max()
        if error > 1.0e-4:
            raise AssertionError("Center of mass moved during continuous flight")
        records.append(write_record(out, run, mission))
        session.save(out / "weftlark" / name, run)
        row = dict(
            leg=i + 1,
            start_s=t0,
            arrival_s=t0 + s["duration_s"],
            end_of_hold_s=d.time,
            goal=" ".join(map(str, angles)),
            mode=s["mode"],
            duration_s=s["duration_s"],
            propellant_kg=s["propellant_kg"],
            positive_work_J=s["positive_work_J"],
            loss=s["loss"],
            attitude_error_deg=s["attitude_error_deg"],
            hold_error_deg=s["hold_error_deg"],
            hold_omega_deg_s=s["hold_omega_deg_s"],
            joint_closure_deg=s["joint_closure_deg"],
            com_drift_from_start_m=float(error),
        )
        rows.append(row)
        print(
            f"{name}   t={d.time:.3f} s    {s['mode']}    "
            f"hold error {s['hold_error_deg']:.3e}°    residual |ω| {s['hold_omega_deg_s']:.2e}°/s",
            flush=True,
        )
        note = (
            f"连续指向第 {i + 1}/{len(goals)} 段。抵达后切断控制 {dwell:g} 秒，回放保持末帧。"
            f"漂浮时的最大姿态误差为 {s['hold_error_deg']:.2e}°。"
        )
        item = replay(run, f"连续 {i + 1}/{len(goals)} · {NAMES[s['mode']]}", note, angles)
        item.update(waypoint=i + 1, routeNext=f"waypoint{i + 2}" if i + 1 < len(goals) else "")
        items.append(item)
    save_csv(out / "summary.csv", rows)
    (out / "plans.json").write_text(
        json.dumps(records, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    )
    (out / "replay.json").write_text(
        json.dumps(items, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    )
    if html:
        standalone(items, out / "index.html")
    return rows
