"""Plan and verify a custom zero-g flight, a pure turn, or both in sequence."""

import argparse
from dataclasses import asdict
from pathlib import Path as Directory
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from . import OUT, VEHICLES
from .authority import stance
from .build import write
from .control.gate import ControlError, record_rejection
from .control.route import SelectedRoute, arguments
from .effort import Vehicle
from .pace import Grid, Timed, optimize
from .path import Course, Path
from .strategy import DIR, PREFERENCES, STYLES, Loss, Planner, enumerate_styles, motion, restrict
from .study import save, simulate
from .vector import Limits


def parser():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    ap.add_argument("--vehicle", choices=VEHICLES, default="rx78")
    ap.add_argument(
        "--reference-layout",
        action="store_true",
        help="Reproduce the early two-body experiment with its hypothetical RCS clusters",
    )
    ap.add_argument(
        "--variant",
        choices=["native", "kit", "main", "leg", "rcs"],
        default="native",
        help="kit fits the Zaku only. main and leg retain RCS",
    )
    ap.add_argument("--shoulder-off", action="store_true", help="Disable both side-facing shoulder jets")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--fixed-nozzles", action="store_true", help="Use fixed axes on the moving links")
    g.add_argument(
        "--gimbal",
        type=float,
        nargs=4,
        metavar=("MAIN", "LEG", "MAIN_RATE", "LEG_RATE"),
        help="Cone half angles (degrees) and slew limits (degrees/s), default 15 10 30 45",
    )
    ap.add_argument(
        "--optimize-vector",
        action="store_true",
        help="Replan transfer timing with the steered axes and compare predicted cost",
    )
    ap.add_argument("--length", type=float, default=84.0, help="Desired COM arc length in metres")
    ap.add_argument("--turns", type=int, choices=(1, 2, 3, 4), default=2)
    ap.add_argument("--side", type=float, default=0.40, help="Lateral-velocity parameter")
    ap.add_argument("--wave", type=float, default=0.08, help="Lateral second harmonic")
    ap.add_argument(
        "--bearing", type=float, default=-20.0, help="Rotate the route about world Z, degrees"
    )
    ap.add_argument("--climb", type=float, default=8.0, help="Tilt the route up in degrees")
    ap.add_argument("--weave", action="store_true", help="Reverse the longitudinal motion repeatedly")
    ap.add_argument(
        "--stance",
        choices=("ready", "omni", "deploy"),
        help="Hold ready or the all-direction pose, or unfold and return during transfer",
    )
    angles = ("YAW", "PITCH", "ROLL")
    ap.add_argument(
        "--face",
        nargs=3,
        type=float,
        metavar=angles,
        help="Hold this inertial orientation during transfer, intrinsic ZYX degrees",
    )
    ap.add_argument("--pure", action="store_true", help="Start at identity, skip the powered transfer")
    end = ap.add_mutually_exclusive_group()
    end.add_argument(
        "--goal",
        nargs=3,
        type=float,
        metavar=angles,
        help="Absolute inertial final orientation, intrinsic ZYX degrees",
    )
    end.add_argument(
        "--turn-vector",
        nargs=3,
        type=float,
        metavar=("X", "Y", "Z"),
        help="Relative rotation vector in degrees in the body frame at jet cutoff",
    )
    ap.add_argument("--reset", action="store_true", help="Return all joints to ready after turning")
    ap.add_argument(
        "--next-goal",
        nargs=3,
        metavar=angles,
        type=float,
        action="append",
        help="Continue to another absolute ZYX target after 2 s unpowered drift. Repeatable",
    )
    ap.add_argument(
        "--optimize-turn",
        action="store_true",
        help="Search for zero-jet strokes and phase timing under the time and work weights",
    )
    ap.add_argument(
        "--planner",
        choices=("auto", "learned", "refine", "search", "baseline"),
        default="auto",
        help="auto uses learned in-domain and baseline otherwise. Applies only to transfer",
    )
    cost = ap.add_mutually_exclusive_group()
    cost.add_argument("--preference", choices=PREFERENCES, default="fast")
    cost.add_argument(
        "--weights",
        nargs=3,
        type=float,
        metavar=("TIME", "FUEL", "WORK"),
        help="Weights on total seconds / 30, equivalent kg / 1000, positive kJ / 300",
    )
    ap.add_argument("--moving", action="store_true", help="Exclude the locked-limb transfer strategy")
    ap.add_argument(
        "--relax-time",
        action="store_true",
        help="Optimize slower transfer timing under the selected loss as well",
    )
    ap.add_argument("--resolution", type=int, choices=range(1, 9), help="Integration frequency / 100 Hz")
    ap.add_argument("--output", type=Directory, default=OUT / "custom", help="Destination for custom.*")
    ap.add_argument(
        "--html", action="store_true", help="Also build an offline viewer using the visual skin"
    )
    ap.add_argument(
        "--plan-only", action="store_true", help="Write forecast.json without a grant or actuation"
    )
    return ap


def route(rig, args, loss):
    c = Course(
        length=args.length,
        turns=args.turns,
        side=args.side,
        wave=args.wave,
        bearing=args.bearing,
        climb=args.climb,
        weave=args.weave,
        face=tuple(args.face) if args.face else None,
    )
    planner = args.planner
    t = perf_counter()
    details = {}
    if args.stance:
        if planner not in ("baseline", "auto") or (args.moving and args.stance != "deploy"):
            raise ValueError("Use auto or baseline with a specified posture")
        c = stance(c, args.stance)
        planner = "baseline"
        details["stance"] = args.stance
    if planner == "auto":
        try:
            restrict(rig, c)
            planner = "learned" if (DIR / "policy.npz").is_file() else "baseline"
        except ValueError as e:
            details["reason"] = str(e)
            planner = "baseline"
    if planner in ("learned", "refine"):
        timed, info = Planner().propose(
            rig,
            c,
            loss,
            refine=planner == "refine",
            allow_rigid=not args.moving,
            relax_time=args.relax_time,
        )
        details.update(learned=info, style=info["style"])
    elif planner == "search":
        if c.weave or c.turns > 2:
            raise ValueError("Use baseline for weaves and routes with more than two turns")
        coefs, costs = enumerate_styles(rig, c)
        i = int(loss.rank(costs[:-1] if args.moving else costs, relax_time=args.relax_time).argmin())
        ratio = loss.dilation(costs[i]) if args.relax_time else 1.0
        timed = Timed(Path(rig.key, motion(c, i)), coefs[i] / ratio**2)
        details.update(style=STYLES[i][0], costs=costs.tolist(), dilation=ratio)
    else:
        kwargs = dict(n=185, count=20, verify=801) if args.stance else {}
        if c.weave or c.turns > 2:
            scale = max(1.0, c.turns / 2)
            kwargs = dict(n=1 + int(184 * scale), count=int(22 * scale), verify=1 + int(800 * scale))
        timed, scaling = optimize(rig, Path(rig.key, c), **kwargs)
        if args.relax_time:
            grid = Grid(rig, timed.path, n=kwargs.get("verify", 481), count=len(timed.c))
            ratio = loss.dilation(grid.metrics(timed.c))
            timed = Timed(timed.path, timed.c / ratio**2)
            details.update(dilation=ratio)
        details.update(scaling=scaling, style=args.stance or "sweep")
    details.update(planner=planner, route_ms=(perf_counter() - t) * 1000)
    return timed, details


def run(args, *, supervision=None):
    if args.plan_only and args.html:
        raise ValueError("The offline viewer needs an executed trajectory")
    target = args.goal is not None or args.turn_vector is not None
    if (args.pure or args.reset or args.optimize_turn or args.next_goal) and not target:
        raise ValueError("Set the first target with --goal or --turn-vector")
    if args.next_goal and not np.isfinite(args.next_goal).all():
        raise ValueError("Follow-up goals must be finite")
    if args.pure and (
        args.face
        or args.weave
        or args.optimize_vector
        or args.moving
        or args.stance
        or args.relax_time
        or args.planner != "auto"
    ):
        raise ValueError("Transfer options cannot be used with --pure")
    if args.stance == "omni" and target:
        raise ValueError("Choose --stance deploy to return to ready before turning")
    if args.output.resolve() in {OUT.resolve(), (OUT / "flights").resolve()}:
        raise ValueError("Choose a separate output directory to preserve the reference study")
    if args.reference_layout:
        blocked = ("rcs_side_l", "rcs_side_r") if args.shoulder_off else ()
        rig = Vehicle(args.vehicle, args.variant, blocked)
    else:
        from .condition import assemble

        if args.variant == "kit" or args.gimbal or args.optimize_vector:
            raise ValueError(
                "Study-only settings require --reference-layout. Use twin.feedback for surveyed vectoring."
            )
        vehicle = assemble(args.vehicle)
        blocked = [
            p.name for p in vehicle.plant.ports if args.shoulder_off and p.name.startswith("shoulder_")
        ]
        rig = vehicle.vehicle(args.variant, blocked=blocked)
    loss = Loss(*args.weights) if args.weights else PREFERENCES[args.preference]
    timed, meta = (None, dict(planner="pure")) if args.pure else route(rig, args, loss)
    goal = None
    limits = None
    if (
        args.reference_layout
        and timed is not None
        and not args.fixed_nozzles
        and (rig.usable & ~rig.aux).any()
    ):
        proposed = Limits(*args.gimbal) if args.gimbal else Limits()
        if (proposed.main_deg and (rig.main & rig.usable).any()) or (
            proposed.leg_deg and (rig.leg & rig.usable).any()
        ):
            limits = proposed
    if target:
        if not np.isfinite(args.goal or args.turn_vector).all():
            raise ValueError("Non-finite terminal rotation")
        if args.goal is not None:
            goal = Rotation.from_euler("ZYX", args.goal, degrees=True)
        else:
            R = Rotation.identity() if args.pure else timed.sample([1.0], 1.0).R[0]
            goal = R * Rotation.from_rotvec(args.turn_vector, degrees=True)
    meta.update(
        experiment="custom",
        installation=rig.data.get("installation", "reference-layout"),
        weights=asdict(loss),
        reset=args.reset,
        goal_zyx=args.goal,
        relative_rotvec=args.turn_vector,
        next_goals=args.next_goal,
    )
    resolution = args.resolution or (6 if args.optimize_turn or args.next_goal else (4 if target else 1))
    follow = [Rotation.from_euler("ZYX", a, degrees=True) for a in args.next_goal or ()]
    selected = SelectedRoute(args, [goal, *follow] if goal is not None else [], supervision)
    z, s = simulate(
        rig,
        timed,
        goal=goal,
        reset=args.reset,
        resolution=resolution,
        metadata=meta,
        limits=limits,
        vector_loss=loss if args.optimize_vector else None,
        relax_vector=args.relax_time,
        turn_loss=loss if args.optimize_turn else None,
        follow=follow,
        on_selected=None if args.plan_only else selected,
    )
    s["loss"] = float(loss.total(s["total_s"], s["fuel_kg"], s["work_kJ"]))
    if selected.journal is None:
        args.output.mkdir(exist_ok=True, parents=True)
        write(args.output / "forecast.json", s)
        print((args.output / "forecast.json").resolve())
        return s
    save(args.output, "custom", z, s)
    selected.save(args.output)
    print(
        f"{s['planner']}  {s.get('style', '')}  J={s['loss']:.5f}  "
        f"distance={s['distance_m']:.3f} m  net={s['net_m']:.3f} m  "
        f"hold={s['hold_error_deg']:.3g} deg  reserve={s['reserve']:.1%}"
    )
    print((args.output / "custom.json").resolve())
    if args.html:
        from .export import html

        file = args.output / "index.html"
        html(file, [args.output / "custom.npz"])
        print(file.resolve())
    return s


def main():
    ap = parser()
    args = ap.parse_args()
    try:
        s = run(args)
    except (ArithmeticError, ValueError, ControlError) as e:
        if isinstance(e, ControlError) or hasattr(e, "execution"):
            path = record_rejection(args.output, e, arguments(args))
            ap.error(f"{e} (see {path})")
        ap.error(str(e))
    if not s["passed"]:
        name = "custom.json" if "weftlark" in s else "forecast.json"
        raise SystemExit(f"Verification failed. Inspect hold and geometry in {name}")


if __name__ == "__main__":
    main()
