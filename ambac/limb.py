"""Steer a free base with just three moving joints of one limb, then reset.

Other joints still carry reaction torques. The closed path initial guess uses
the area response at READY. SLSQP and the forward simulator both use the
nonlinear plant, including the full 16-axis torque and rate restrictions.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from .access import GROUPS, configuration, curvature
from .continuation import HI, LO, READY, Transfer, shape_basis
from .experiment import RESULTS, save_csv
from .origin_controls import DEST, MIXED
from .origin_data import playback
from .origin_study import BASE, initial_state, record, restore, save_trace, write_json
from .origin_verify import bound_gap
from .spatial import rotation
from .spatial_export import orientation

OUT = DEST / "limb"
AXES = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1), "diag": (1, 1, 1)}
KEYS = ("pitch", "spread", "bend")


def seeds(task, ids, matrix, cycles):
    """For controls u,v of the spline, area vector is alpha * (u cross v)."""
    area = np.linalg.solve(matrix, task.relative.as_rotvec() / cycles)
    # Columns of the curvature are xy, yz, zx. Normals are z, x, y.
    normal = np.roll(area, -1)
    magnitude = np.linalg.norm(normal)
    n = normal / magnitude
    u = np.cross(n, np.eye(3)[np.argmin(abs(n))])
    u /= np.linalg.norm(u)
    pair = np.stack([u, np.cross(n, u)])
    pos, vel = shape_basis(400)[:2]
    alpha = np.trapezoid(pos[:, 0] * vel[:, 1], dx=1 / 400)
    amp = min(1.55, np.sqrt(magnitude / alpha))
    choices = []
    for a in np.arange(32) * np.pi / 16:
        ca, sa = np.cos(a), np.sin(a)
        rel = np.array([[ca, sa], [-sa, ca]]) @ pair * amp
        k = np.tile(READY, (3, 1))
        k[:2, ids] += rel
        factor = np.where(
            rel < 0,
            (LO[list(ids)] + 0.015 - READY[list(ids)]) / (rel - 1e-12),
            (HI[list(ids)] - 0.015 - READY[list(ids)]) / (rel + 1e-12),
        )
        choices.append((factor.min(), k))
    choices.sort(key=lambda item: -item[0])
    return [choices[j][1] for j in (0, 8, 16, 24)]


def verify(task, proposal, name, group, steps):
    ids = GROUPS[group]
    held = np.setdiff1d(np.arange(16), ids)
    p = proposal.plan
    if (
        p.mount != "off"
        or not p.closed
        or np.any(np.asarray(p.keys).reshape(-1, 16)[:, held] != READY[held])
    ):
        raise ValueError("Unexpected movement or RCS command in a single-limb test")
    run = task.verify(proposal, name, steps=steps, state=initial_state(task))
    s = run.stats
    a = run.data
    change = np.rad2deg(np.abs(a["qpos"][:, 7:] - READY))
    stops = np.arange(steps, len(a["t"]), steps)
    goals = task.start * Rot.from_rotvec(
        np.outer(np.arange(1, p.cycles + 1) / p.cycles, task.relative.as_rotvec())
    )
    error = (goals.inv() * rotation(a["qpos"][stops, 3:7])).magnitude()
    s.update(
        limb=group,
        held_excursion_deg=change[:, held].max(),
        held_torque_Nm=np.abs(a["tau"][:, held]).max(),
        loop_error_deg=np.rad2deg(error.max()),
        loop_closure_deg=change[stops].max(),
        loop_speed_deg_s=a["speed_deg_s"][stops].max(),
        loop_joint_rate_deg_s=np.rad2deg(np.abs(a["qvel"][stops, 6:]).max()),
        **{f"{key}_excursion_deg": change[:, i].max() for key, i in zip(KEYS, ids, strict=True)},
    )
    for key in (
        "held_excursion_deg",
        "loop_error_deg",
        "loop_closure_deg",
        "loop_speed_deg_s",
        "loop_joint_rate_deg_s",
    ):
        if not 0 <= s[key] < 0.001:
            raise AssertionError(f"Check failed for {key}: {s[key]}")
    if s["propellant_kg"] != 0:
        raise AssertionError("Unexpected fuel use")
    return run


def solve(group, goal, *, cycles=0, start=None, steps=800, name="solo", options=BASE):
    if group not in GROUPS or cycles < 0 or steps < 400 or steps % 20:
        raise ValueError("检查肢体名称、循环次数和每圈步数。步数应是至少 400 的 20 倍数。")
    z = Transfer(goal, start=start, options=replace(options, reset=True, mode="ambac"), lock_twist=True)
    ids = GROUPS[group]
    if z.relative.magnitude() < 1.0e-12:
        c = z.candidate(np.tile(READY, (3, 1)), True, 1, 0.5, False)
        return z, c, verify(z, c, name, group, steps)
    matrix = curvature(configuration(z.conn.m)[1], ids)[3].astype(float)
    first = max(1, int(np.ceil(np.rad2deg(z.relative.magnitude()) / 8.000001)))
    counts = [cycles] if cycles else [first * 2**i for i in range(5)]
    for count in counts:
        for k in seeds(z, ids, matrix, count)[: 4 if cycles else 2]:
            c = z.trial(seed_keys=k, closed=True, active=ids, cycles=count, iterations=32)
            if c is None:
                continue
            try:
                proposal = z.dense(c)
                return z, proposal, verify(z, proposal, name, group, steps)
            except (ValueError, AssertionError) as e:
                z.rejections.append(str(e))
    raise ValueError(f"{name} 未找到合格的三关节回环。可增加 --cycles。{z.rejections[-2:]}")


def archive(folder, task, run, coarse, steps, trace):
    name = run.plan.name
    info = record(task, run)
    info["steps_per_cycle"] = steps
    info["coarse_stats"] = coarse.stats
    info["clearance"] = bound_gap(task.conn.m, run.plan, run.stats["min_clearance_m"])
    info["step_change_deg"] = np.rad2deg(
        (rotation(coarse.data["qpos"][-1, 3:7]).inv() * rotation(run.data["qpos"][-1, 3:7])).magnitude()
    )
    write_json(folder / (name + ".json"), info)
    if trace:
        save_trace(folder / (name + ".npz"), run, ticks=max(320, run.plan.cycles * 96))
    keys = [
        "limb",
        "target_angle_deg",
        "cycles",
        "duration_s",
        "positive_work_J",
        "propellant_kg",
        "held_torque_Nm",
        "held_excursion_deg",
        "loop_error_deg",
        "loop_closure_deg",
        "loop_speed_deg_s",
        "loop_joint_rate_deg_s",
        "requested_torque_Nm",
        "peak_rate_deg_s",
        "min_clearance_m",
        "slack_fraction",
        "hold_error_deg",
        "hold_omega_deg_s",
        "pitch_excursion_deg",
        "spread_excursion_deg",
        "bend_excursion_deg",
        "H_error_Nms",
        "max_com_drift_m",
    ]
    return dict(
        name=name,
        **{k: run.stats[k] for k in keys},
        coarse_error_deg=coarse.stats["hold_error_deg"],
        step_change_deg=info["step_change_deg"],
        gap_lower_m=info["clearance"]["gap_lower_m"],
    )


def cases():
    for group in GROUPS:
        yield "solo_" + group + "_mixed", group, orientation(MIXED), 15, True
        for angle in (1, 3, 8, -3):
            for axis, v in AXES.items():
                key = f"solo_{group}_{axis}_{angle}".replace("-", "n")
                goal = Rot.from_rotvec(np.deg2rad(angle) * np.asarray(v) / np.linalg.norm(v))
                yield key, group, goal, 0, angle == 3


def study(job):
    (name, group, goal, loops, trace), replay = job
    if replay:
        rec = json.loads((OUT / (name + ".json")).read_text())
        task, c = restore(rec)
        if (goal.inv() * task.goal).magnitude() > 1.0e-9:
            raise ValueError("Wrong target for " + name)
        coarse = verify(task, c, name, group, 800)
    else:
        task, c, coarse = solve(group, goal, cycles=loops, name=name)
    fine = verify(task, c, name, group, 1600)
    row = archive(OUT, task, fine, coarse, 1600, trace)
    print(name, f"{row['duration_s']:.3f} s / {row['cycles']} loops", flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", action="store_true")
    parser.add_argument("--replay", action="store_true", help="加密复核已存的 68 条单肢指令")
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--limb", choices=tuple(GROUPS), default="left_leg")
    parser.add_argument("--goal", type=float, nargs="+", default=MIXED)
    parser.add_argument("--start", type=float, nargs="+", default=[0.0, 0.0, 0.0])
    parser.add_argument("--cycles", type=int, default=0, help="指定回环数，默认自动尝试")
    parser.add_argument("--out", type=Path, default=RESULTS / "custom" / "limb")
    parser.add_argument("--html", action="store_true")
    args = parser.parse_args()
    if args.study or args.replay:
        OUT.mkdir(parents=True, exist_ok=True)
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            rows = list(pool.map(study, [(item, args.replay) for item in cases()]))
        save_csv(OUT / "summary.csv", rows)
        return
    folder = args.out.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    z, c, coarse = solve(
        args.limb, orientation(args.goal), cycles=args.cycles, start=orientation(args.start)
    )
    fine = verify(z, c, "solo", args.limb, 1600)
    row = archive(folder, z, fine, coarse, 1600, True)
    save_csv(folder / "summary.csv", [row])
    print(
        f"{args.limb}   {row['cycles']} 个回环   {row['duration_s']:.3f} s   {row['positive_work_J'] / 1000:.1f} kJ   断控角差 {row['hold_error_deg']:.6g}°"
    )
    if args.html:
        from scripts.origin_report import custom

        custom(
            folder / "index.html",
            dict(solo=playback(record(z, fine), fine.data, max(260, fine.plan.cycles * 72))),
        )
    print(folder)


if __name__ == "__main__":
    main()
