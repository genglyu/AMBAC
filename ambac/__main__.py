"""Reproducible command-line entry point for arbitrary rest-to-rest orientation."""

import argparse
from pathlib import Path

from .mission import Options, Weights
from .spatial_export import NAMES, RESULTS, orientation, replay, standalone, write_record
from .spin import mission_for
from .twin.control.articulated import execute
from .twin.control.gate import ControlError, record_rejection


def report(s):
    print(f"{NAMES[s['mode']]}   {'复位' if s['closed'] else '屈肢停稳'}   {s['cycles']} 个动作周期")
    print(
        f"转角 {s['target_angle_deg']:.5f}°   末态误差 {s['attitude_error_deg']:.3e}°   "
        f"末态角速度 {s['final_omega_deg_s']:.3e} °/s"
    )
    print(
        f"断控漂浮 {s['hold_s']:g} s   最大姿态误差 {s['hold_error_deg']:.3e}°   "
        f"最大角速度 {s['hold_omega_deg_s']:.3e} °/s"
    )
    print(
        f"耗时 {s['duration_s']:.4f} s   推进剂 {s['propellant_kg']:.5f} kg   "
        f"关节正功 {s['positive_work_J'] / 1000:.4f} kJ"
    )
    print(f"J = {s['loss_fuel']:.6f} + {s['loss_work']:.6f} + {s['loss_time']:.6f} = {s['loss']:.6f}")


def main():
    p = argparse.ArgumentParser(description="AMBAC · 零重力三轴转向实验")
    sub = p.add_subparsers(dest="command", required=True)
    from .origin_turn import add_args

    add_args(sub.add_parser("origin", help="16 轴自由基座，可连续指定多个目标"))
    server = sub.add_parser("serve", help="启动本机交互式实验室")
    server.add_argument("--lab", action="store_true", help="打开 16 / 20 轴自由基座实验室")
    server.add_argument("--port", type=int, default=8765)
    server.add_argument("--open", action="store_true", dest="open_browser")
    turn = sub.add_parser("turn", help="规划、验证并导出一次三维机动")
    turn.add_argument(
        "--goal",
        nargs="+",
        type=float,
        default=[17.0, -21.0, 33.0],
        help="偏航 俯仰 滚转（度）或四元数 w x y z",
    )
    turn.add_argument(
        "--start", nargs="+", type=float, default=[0.0, 0.0, 0.0], help="初始姿态，格式与 --goal 相同"
    )
    turn.add_argument(
        "--omega", nargs=3, type=float, default=(0.0, 0.0, 0.0), help="初始机体系角速度 X Y Z，°/s"
    )
    turn.add_argument(
        "--weights", nargs=3, type=float, default=(1.0, 1.0, 1.0), metavar=("FUEL", "WORK", "TIME")
    )
    turn.add_argument("--mode", choices=["auto", "ambac", "jets", "hybrid"], default="auto")
    turn.add_argument("--allow-bent", action="store_true", help="允许不复位，仍须停稳")
    turn.add_argument("--lock-bends", action="store_true", help="将四个肘膝关节控制在零角度")
    turn.add_argument(
        "--fixed-axes", action="store_true", help="腕踝改用六向固定喷口，各组共用 1 kN 上限"
    )
    turn.add_argument("--cap", type=float, default=100.0, help="单关节峰值扭矩，kN·m")
    turn.add_argument("--rate", type=float, default=90.0, help="单关节峰值转速，°/s")
    turn.add_argument("--refine", type=int, default=36, help="局部搜索迭代次数，0 表示快速筛选")
    turn.add_argument("--multistart", action="store_true", help="对从静止出发的协同动作做多初值局部搜索")
    turn.add_argument("--steps", type=int, default=2400, help="每周期积分步数，使用 20 的倍数")
    turn.add_argument("--dwell", type=float, default=2.0, help="断控漂浮验证时间，秒")
    turn.add_argument("--out", type=Path, default=RESULTS / "custom")
    turn.add_argument("--no-html", action="store_true", help="仅导出原始记录")
    trip = sub.add_parser("route", help="多段连续规划，每个目标均复位并断控漂浮")
    trip.add_argument("--to", action="append", nargs="+", type=float, help="可反复指定三个角或四元数")
    trip.add_argument("--start", nargs="+", type=float, default=[0.0, 0.0, 0.0])
    trip.add_argument("--mode", choices=["auto", "ambac", "jets", "hybrid"], default="auto")
    trip.add_argument("--weights", nargs=3, type=float, default=(1.0, 1.0, 1.0))
    trip.add_argument("--refine", type=int, default=12)
    trip.add_argument("--dwell", type=float, default=2.0)
    trip.add_argument("--fixed-axes", action="store_true", help="改用六向固定喷口")
    trip.add_argument("--out", type=Path, default=RESULTS / "route")
    trip.add_argument("--no-html", action="store_true")
    args = p.parse_args()
    try:
        if args.command == "origin":
            from .origin_turn import run_cli

            return run_cli(args)
        if args.command == "serve":
            from .server import serve

            return serve(args.port, args.open_browser, args.lab)
        if args.command == "route":
            from .route import DEFAULT, route

            options = Options(
                Weights(*args.weights), args.mode, refine=args.refine, fixed_axes=args.fixed_axes
            )
            route(
                args.to or DEFAULT,
                args.start,
                options,
                args.out,
                dwell=args.dwell,
                html=not args.no_html,
            )
            print(args.out.resolve())
            return
        if args.steps < 20 or args.steps % 20:
            p.error("步数必须是 20 的正整数倍以对齐推力切换")
        opts = Options(
            Weights(*args.weights),
            args.mode,
            not args.allow_bent,
            args.cap * 1000.0,
            args.rate,
            args.refine,
            args.lock_bends,
            args.fixed_axes,
            args.multistart,
        )
        mission = mission_for(orientation(args.goal), orientation(args.start), opts, args.omega)
        out = args.out.resolve()
        if out == RESULTS.parent:
            p.error("请为输出选择单独的子目录，避免覆盖独立回放")
        selected = mission.run("custom", args.steps, args.dwell)
        run, session = execute(mission, selected, args.steps, args.dwell)
        report(run.stats)
        write_record(out, run, mission, rich=True)
        session.save(out, run, rich=True)
        item = replay(run, "自定 · " + NAMES[run.stats["mode"]], requested=args.goal)
        if not args.no_html:
            standalone(item, out / "index.html")
        print(out)
    except (ValueError, ArithmeticError, ControlError, AssertionError) as exc:
        if hasattr(exc, "execution") and hasattr(args, "out"):
            path = record_rejection(args.out, exc, exc.execution.manifest["request"])
            p.error(f"{exc} (see {path})")
        p.error(str(exc))


if __name__ == "__main__":
    main()
