"""Plan one or more 16-axis turns using actual, unedited handovers between goals."""

import csv
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from .continuation import READY, Transfer
from .experiment import RESULTS, save_csv
from .mission import Options, Weights
from .origin import ARMATURE, Layout, dexterous, dexterous_xml
from .origin_controls import DEST, MIXED
from .origin_data import playback
from .origin_study import initial_state, record, save_trace, write_json
from .origin_verify import bound_gap
from .spatial import rotation
from .spatial_export import orientation
from .twin.control.articulated import execute


def add_args(parser):
    parser.add_argument(
        "--start",
        nargs="+",
        type=float,
        default=(0.0, 0.0, 0.0),
        help="初始偏航 俯仰 滚转，或 w x y z 四元数",
    )
    parser.add_argument(
        "--goal", action="append", nargs="+", type=float, help="绝对目标姿态，可多次指定。默认 17 -21 33"
    )
    parser.add_argument("--stage", choices=["early", "middle"], default="early")
    parser.add_argument(
        "--carry",
        choices=["arm", "back", "core", "none"],
        default="arm",
        help="左臂持盾、背负、等质量配重或不携带外载",
    )
    parser.add_argument("--shield", type=float, default=3000.0, help="盾质量 kg，60 t 总质量保持不变")
    parser.add_argument(
        "--reserve", type=float, default=0.10, help="终点每轴到最近限位的最小行程比例，0 到 0.4"
    )
    parser.add_argument("--reset", action="store_true", help="要求各段结束时回到各段起始构型")
    parser.add_argument("--mode", choices=["ambac", "hybrid", "auto", "jets"], default="ambac")
    parser.add_argument(
        "--weights", nargs=3, type=float, default=[0.0, 0.0, 1.0], metavar=("FUEL", "WORK", "TIME")
    )
    parser.add_argument("--cap", type=float, default=100.0, help="单轴扭矩上限 kN·m")
    parser.add_argument("--rate", type=float, default=90.0, help="关节角速度上限 °/s")
    parser.add_argument("--power-kw", type=float, default=0.0, help="正机械功率总上限 kW，0 表示不设限")
    parser.add_argument("--pod", type=float, default=1000.0, help="每组姿态喷口的供给上限 N")
    parser.add_argument("--fixed-axes", action="store_true", help="姿态喷口切换到六向固定阀")
    parser.add_argument("--lock-bends", action="store_true", help="锁住肘、膝")
    parser.add_argument("--lock-twist", action="store_true", help="锁住肩、髋扭转")
    parser.add_argument("--bias", type=float, default=0.0, help="附加终态偏离准备姿势的惩罚系数")
    parser.add_argument("--steps", type=int, default=2000, help="每周期积分步数，20 的倍数")
    parser.add_argument("--dwell", type=float, default=2.0, help="每段后的无控制验证时长 s")
    parser.add_argument("--refine", type=int, default=50, help="每条候选的局部优化迭代上限")
    parser.add_argument("--multistart", action="store_true", help="增加局部优化初值")
    parser.add_argument("--out", type=Path, default=RESULTS / "custom" / "origin")
    parser.add_argument("--no-html", action="store_true", help="仅导出状态、命令与数值记录")


def parse(params):
    def number(key, default, lo, hi):
        x = float(params.get(key, default))
        if not lo <= x <= hi:
            raise ValueError(f"{key} 需在 {lo:g} 和 {hi:g} 之间")
        return x

    cap = number("cap", 100.0, 0.1, 50000.0)
    rate = number("rate", 90.0, 1.0, 1.0e4)
    power = number("power_kw", 0.0, 0.0, 1.0e7)
    pod = number("pod", 1000.0, 1.0, 1.0e6)
    w = np.asarray(params.get("weights", [0.0, 0.0, 1.0]), float)
    if w.shape != (3,) or not np.isfinite(w).all() or w.max() > 1.0e3:
        raise ValueError("需要三个有限的损失权重")
    options = Options(
        weights=Weights(*w.tolist()),
        mode=params.get("mode", "ambac"),
        reset=bool(params.get("reset", False)),
        cap=cap * 1000,
        rate=rate,
        refine=int(number("refine", 42.0, 1.0, 200.0)),
        lock_bends=bool(params.get("lock_bends", False)),
        fixed_axes=bool(params.get("fixed_axes", False)),
        multistart=bool(params.get("multistart", False)),
        power_limit=power * 1000 or None,
        pod_limit=pod,
    )
    layout = Layout(
        stage=params.get("stage", "early"),
        carry=params.get("carry", "arm"),
        shield=number("shield", 3000.0, 0.0, 7000.0),
    )
    return dict(
        options=options,
        layout=layout,
        reserve=number("reserve", 0.10, 0.0, 0.40),
        lock_twist=bool(params.get("lock_twist", False)),
        bias=number("bias", 0.0, 0.0, 100.0),
    )


def hints(z):
    """Reuse only compatible shapes. Always re-time, re-shoot and verify them."""
    opts = z.options
    if opts.lock_bends or z.lock_twist or np.max(np.abs(z.q0 - READY)) > 1.0e-8:
        return []
    seeds = []
    for folder in ("plans", "extended"):
        for f in sorted((DEST / folder).glob("*.json")):
            if f.name.endswith("_seeds.json"):
                continue
            rec = json.loads(f.read_text())
            if Layout(**rec["layout"]) != z.layout:
                continue
            p = rec["plan"]
            rel = rotation(p["start"]).inv() * rotation(p["goal"])
            if (rel.inv() * z.relative).magnitude() > 1.0e-7:
                continue
            kind = rec["stats"]["mode"]
            if opts.mode not in ("auto", kind) or (opts.reset and not rec["stats"]["closed"]):
                continue
            if rec["stats"]["slack_fraction"] + 1.0e-7 < z.reserve:
                continue
            try:
                c = z.candidate(
                    p["keys"], p["direct"], p["cycles"], p["duty"], any(p["moment"]), p["moment"]
                )
                c.source = "archive"
                seeds.append(c)
            except (ValueError, np.linalg.LinAlgError):
                pass
    return seeds


def apply_goal(z, state, steps, dwell, name, fast=False):
    seeds = hints(z)
    if not seeds or not fast:
        try:
            z.search(quick=fast)
        except ValueError:
            if not seeds and z.options.mode != "ambac":
                raise
    z.candidates.extend(seeds)
    if not z.candidates:
        # A resting, closed loop is a candidate for a relaxed request whenever
        # the current posture already provides sufficient room.
        try:
            z.search()
        except ValueError:
            pass
    if z.candidates:
        try:
            r = z.run(name, steps=steps, dwell=dwell, state=state)
            return r
        except ValueError:
            if fast:
                try:
                    z.search()
                    return z.run(name, steps=steps, dwell=dwell, state=state)
                except ValueError:
                    pass
    if z.options.mode in ("ambac", "auto") and np.max(np.abs(z.q0 - READY)) < 1.0e-9:
        from .mobility import closed_candidate

        for scale in (8.0, 5.0, 3.0):
            cycles = max(1, int(np.ceil(np.rad2deg(z.relative.magnitude()) / scale)))
            try:
                z.candidates = [closed_candidate(z, cycles)]
                return z.run(name, steps=steps, dwell=dwell, state=state)
            except ValueError:
                continue
    raise ValueError("未找到通过限位、间隙和停稳检查的解。可放宽终点余量或尝试协同模式。")


def solve(params, goals=None, *, steps=1600, dwell=2.0, fast=False, supervision=None, archive=None):
    if steps < 400 or steps % 20 or not 0.01 <= dwell <= 120.0:
        raise ValueError("积分步数应为至少 400 的 20 倍数，漂浮验证时长应为 0.01 至 120 秒")
    config = parse(params)
    start = orientation(params.get("start", (0.0, 0.0, 0.0)))
    targets = [orientation(g) for g in (goals or [params.get("goal", MIXED)])]
    m = dexterous(config["layout"])
    state = None
    previous = None
    for i, goal in enumerate(targets):
        if state is not None:
            start = rotation(state.qpos[3:7])
        z = Transfer(goal, start, READY if state is None else state.qpos[7:], plant=m, **config)
        if state is None:
            state = initial_state(z)
        start_s = state.time
        # Search may try several plans. Only execution advances the handoff state.
        preview = mj.MjData(m)
        mj.mj_copyData(preview, m, state)
        selected = apply_goal(z, preview, steps, dwell, f"custom_{i + 1:02d}", fast)
        run, session = execute(
            z, selected, steps, dwell, plant=m, state=state, previous=previous, supervision=supervision
        )
        previous = session.journal.manifest["run"]
        if archive is not None:
            session.save(archive / run.plan.name, run)
        rec = record(z, run)
        rec.update(
            armature_kg_m2=ARMATURE,
            start_s=start_s,
            coast_end_s=state.time,
            clearance=bound_gap(m, run.plan, run.stats["min_clearance_m"]),
        )
        yield rec, run, m


def web(params):
    # Keep interactive work finite. The command line accepts longer routes.
    params = dict(params, refine=40, multistart=False)
    rec, run, _ = next(solve(params, fast=True))
    return playback(rec, run.data)


def run_cli(args):
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    frames = {}
    for rec, run, m in solve(
        vars(args), args.goal or [MIXED], steps=args.steps, dwell=args.dwell, archive=out / "weftlark"
    ):
        name = run.plan.name
        frames[name] = playback(rec, run.data)
        save_trace(out / (name + ".npz"), run, len(run.data["t"]) - 1)
        write_json(out / (name + ".json"), rec)
        (out / "model.xml").write_text(dexterous_xml(Layout(**rec["layout"])))
        with (out / (name + ".csv")).open("w", newline="") as f:
            writer = csv.writer(f)
            cols = [m.actuator(i).name for i in range(m.nu)]
            writer.writerow(
                [
                    "t_mission_s",
                    "base_w",
                    "base_x",
                    "base_y",
                    "base_z",
                    "wx_deg_s",
                    "wy_deg_s",
                    "wz_deg_s",
                    *[k + "_deg" for k in cols],
                    *[k + "_Nm" for k in cols],
                    "positive_power_W",
                    "positive_work_J",
                    "fuel_kg",
                ]
            )
            a = run.data
            writer.writerows(
                np.column_stack(
                    [
                        rec["start_s"] + a["t"],
                        a["qpos"][:, 3:7],
                        a["omega_deg_s"],
                        a["joint_deg"],
                        a["tau"],
                        a["power"],
                        a["integral"][:, 9],
                        a["fuel"],
                    ]
                )
            )
        s = run.stats
        rows.append(dict(start_s=rec["start_s"], coast_end_s=rec["coast_end_s"], **s))
        print(
            f"{name}   {s['duration_s']:.3f} s   {s['propellant_kg']:.4f} kg   {s['positive_work_J'] / 1000:.2f} kJ   余量 {s['slack_fraction']:.1%}   断控最大误差 {s['hold_error_deg']:.3g}°"
        )
        save_csv(out / "summary.csv", rows)
    if not args.no_html:
        from scripts.origin_report import custom

        custom(out / "index.html", frames)
    print(out)
