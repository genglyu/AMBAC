"""Run a scoped adaptive or ground experiment, or verify an offline AMBAC record."""

import argparse
import json
from contextlib import nullcontext
from pathlib import Path

from .archive import check_pair
from .gate import ControlError, record_rejection, replay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="op", required=True)
    archive = commands.add_parser("archive", help="Check a 40 ms paired contact recovery record")
    archive.add_argument("folder", type=Path)
    audit = commands.add_parser("replay", help="Compare a saved execution with a fresh receiver")
    audit.add_argument("folder", type=Path)
    audit.add_argument("--receiver", type=Path)
    adaptive = commands.add_parser(
        "adapt", help="Probe a hidden simulated body and adapt the attitude servo"
    )
    adaptive.add_argument("job", type=Path)
    adaptive.add_argument("--scene", type=Path, required=True, help="Private simulation setup")
    adaptive.add_argument("--memory", type=Path, help="Optional simulation experience candidate")
    adaptive.add_argument("--practice", type=Path, help="Save an updated candidate to a new file")
    adaptive.add_argument("--step-us", type=int, choices=(2500, 5000), default=5000)
    adaptive.add_argument("--noise", type=Path, help="Sensor standard deviations")
    adaptive.add_argument("--seed", type=int, default=0)
    adaptive.add_argument("--fixed-probes", action="store_true", help="Ablate reactive probe changes")
    adaptive.add_argument(
        "--forecast-workers",
        type=int,
        choices=range(1, 7),
        default=1,
        help="Numerical forecast workers, started before this trial",
    )
    adaptive.add_argument("--output", type=Path, required=True)
    observe = commands.add_parser("identify", help="Reconstruct from recorded probe measurements alone")
    observe.add_argument("observations", type=Path)
    observe.add_argument("--feedback", type=Path, help="Recompute moving mass from optical tracks")
    derive = commands.add_parser(
        "reconstruct", help="Repeat the adaptive decision and nominal torque proposals offline"
    )
    derive.add_argument("folder", type=Path, help="Request, observations and feedback JSON files")
    derive.add_argument("--memory", type=Path, help="Original practice input, if used")
    for command in (adaptive, derive):
        method = command.add_mutually_exclusive_group()
        method.add_argument(
            "--paths", type=Path, help="Propose and repair a registered shape JSON library"
        )
        command.add_argument("--fixed-shape", action="store_true", help="Ablation with no shape repair")
        command.add_argument(
            "--anticipate",
            action="store_true",
            help="Refit floating mass and distribute residuals before terminal trim",
        )
        command.add_argument(
            "--keep-inertia", action="store_true", help="Ablate first-moment refitting in --anticipate"
        )
        command.add_argument(
            "--coarse-preview",
            action="store_true",
            help="Ablation: only check every 40 ms during a revision",
        )
        command.add_argument(
            "--ranker", type=Path, help="Order single-arm candidates using a compatible ranker JSON"
        )
        command.add_argument(
            "--neighbours",
            action="store_true",
            help="Try adjacent single-arm templates if the first fails",
        )
        command.add_argument(
            "--strokes", type=Path, help="Optional sensor-indexed periodic arm proposals"
        )
        method.add_argument(
            "--retained", help="Paired simulation bank: local, large or a candidate JSON[.gz]"
        )
        command.add_argument(
            "--screen", action="store_true", help="Compare corrected clocks with --retained large"
        )
        method.add_argument("--adviser", help="Frozen model NPZ, or a fixed/local comparison rule")
        method.add_argument(
            "--common",
            action="store_true",
            help="Require a common feedback strategy across sampled mass and damage estimates",
        )
        command.add_argument(
            "--probe-profile", choices=("standard", "observe", "vary"), default="standard"
        )
    derive.add_argument("--fixed-probes", action="store_true", help="Use the fixed-probe ablation")
    derive.add_argument("--reference", action="store_true", help="Use the nominal-model ablation")
    derive.add_argument("--output", type=Path, help="Save recomputed proposals and estimates to NPZ")
    move = commands.add_parser("move", help="Execute a composed running sequence with measured support")
    move.add_argument("name", help="rx78, zaku or an existing loaded course")
    move.add_argument("--sequence", help="For example 'run:4 jump run:4' or 'run:6'")
    move.add_argument(
        "--feedback",
        choices=("sensed", "follow", "instant", "shared", "timed", "joint"),
        help="Default: follow for zaku-launcher with sensors, sensed otherwise",
    )
    move.add_argument(
        "--sensors", type=Path, help="Use onboard estimation with this sensor configuration"
    )
    move.add_argument("--seed", type=int, default=0)
    move.add_argument(
        "--blackout",
        type=float,
        nargs=2,
        metavar=("START_S", "DURATION_S"),
        help="Simulate missed camera exposures only",
    )
    move.add_argument(
        "--side-push",
        nargs=2,
        type=float,
        metavar=("TIME_S", "DELTA_V_M_S"),
        help="Unannounced 80 ms lateral impulse supplied by the simulation",
    )
    move.add_argument("--step-us", type=int, choices=(125, 250, 500), default=500)
    move.add_argument("--output", type=Path, required=True)
    estimate = commands.add_parser(
        "balance", help="Rebuild a biped estimate from measurement ports only"
    )
    estimate.add_argument("folder", type=Path, help="Folder with request.json and sensors.npz")
    estimate.add_argument("--output", type=Path, help="Save the derived state arrays to a new NPZ")
    ground = commands.add_parser("course", help="Run a new ground simulation using saved knots")
    ground.add_argument("name", help="rx78, zaku or the name of a loaded course")
    ground.add_argument("--step-us", type=int, choices=(125, 250, 500), default=250)
    ground.add_argument(
        "--ablate", action="store_true", help="Omit direction feedback in a loaded trial"
    )
    ground.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        adviser = None
        if getattr(args, "paths", None):
            from .adaptive.path import PathBook

            if args.coarse_preview and not args.anticipate:
                raise ValueError("Use --coarse-preview with --anticipate")
            book = PathBook
            if args.neighbours:
                from .adaptive.neighbour import SinglePassBook

                if not args.anticipate or not args.strokes:
                    raise ValueError("Use --neighbours with --anticipate and --strokes")
                book = SinglePassBook
            adviser = book.read(
                args.paths,
                deform=not args.fixed_shape,
                strokes=args.strokes,
                anticipate=args.anticipate,
                keep_inertia=args.keep_inertia,
                interleave=args.anticipate and not args.coarse_preview,
            )
            if args.ranker:
                if not args.neighbours or args.keep_inertia or args.coarse_preview:
                    raise ValueError("Use --ranker with the complete --neighbours predictor")
                from dataclasses import replace

                from .adaptive.ranker import Ranker

                adviser = replace(adviser, ranker=Ranker.read(args.ranker, adviser.practice))
        elif (
            getattr(args, "fixed_shape", False)
            or getattr(args, "strokes", None)
            or getattr(args, "anticipate", False)
            or getattr(args, "keep_inertia", False)
            or getattr(args, "neighbours", False)
            or getattr(args, "ranker", None)
            or getattr(args, "coarse_preview", False)
        ):
            raise ValueError("Shape options including --neighbours require --paths")
        if getattr(args, "adviser", None):
            from .adaptive.adviser import Adviser

            adviser = Adviser.read(args.adviser)
        if getattr(args, "screen", False) and not args.retained:
            raise ValueError("--screen requires --retained")
        if getattr(args, "retained", None):
            from .retained import load_bank, proposer

            if args.memory or args.fixed_probes or getattr(args, "reference", False):
                raise ValueError("Use a retained proposer only with the normal identification loop")
            path = args.job if args.op == "adapt" else args.folder / "request.json"
            adviser = proposer(
                load_bank(args.retained), json.loads(path.read_text()), screen=args.screen
            )
        if args.op == "archive":
            result = check_pair(args.folder)
        elif args.op == "identify":
            from .adaptive.identify import reconstruct

            observations = json.loads(args.observations.read_text())
            result = reconstruct(observations).record
            if args.feedback:
                from .adaptive.load_track import recheck

                result["load_reviews"] = recheck(observations, json.loads(args.feedback.read_text()))
        elif args.op == "reconstruct":
            from .adaptive.reconstruction import derive as recompute
            from .adaptive.reconstruction import load_channels

            reconstruction = recompute(
                *load_channels(args.folder),
                memory=None if args.memory is None else json.loads(args.memory.read_text()),
                reference=args.reference,
                common=args.common,
                adviser=adviser,
                fixed_probes=args.fixed_probes,
                probe_profile=args.probe_profile,
            )
            result = reconstruction.report()
            if args.output:
                import numpy as np

                with args.output.open("xb") as destination:
                    np.savez(destination, **reconstruction.arrays)
        elif args.op == "adapt":
            from .adaptive.execution import adapt, parse
            from .adaptive.experience import practice
            from .adaptive.parallel import ForecastPool

            memory = None if args.memory is None else json.loads(args.memory.read_text())
            noise = None if args.noise is None else json.loads(args.noise.read_text())
            if args.practice and args.practice.exists():
                raise ValueError("Choose a new file for the experience candidate")
            if args.fixed_probes and args.practice:
                raise ValueError("Probe ablations do not generate practice examples")
            if (adviser or args.common) and args.practice:
                raise ValueError("Keep model evaluation separate from catalogue practice")
            job = json.loads(args.job.read_text())
            count = args.forecast_workers
            with ForecastPool(count, [parse(job)[0]]) if count > 1 else nullcontext() as pool:
                run = adapt(
                    job,
                    json.loads(args.scene.read_text()),
                    memory=memory,
                    seed=args.seed,
                    noise=noise,
                    fixed_probes=args.fixed_probes,
                    probe_profile=args.probe_profile,
                    step=args.step_us * 1e-6,
                    pool=pool,
                    adviser=adviser,
                    common=args.common,
                )
            run.save(args.output)
            result = run.report["weftlark"] | dict(
                estimate=run.report["estimate"],
                load_reviews=run.report["load_reviews"],
                strategy=run.report["selected"],
                common=run.report["common"],
                adviser=run.report["adviser"],
                proposal_ms=run.report["proposal_ms"],
                completed_with=run.report["completed_with"],
                replans=run.report["replans"],
                forecast_workers=count,
                worker_setup_ms=pool.setup_ms if pool else 0.0,
                frame_to_advice_ms=run.report["frame_to_advice_ms"],
                total_decision_ms=run.report["total_decision_ms"],
                forecasts=run.report["forecasts"],
                forecast_ms=run.report["forecast_ms"],
            )
            if args.practice and result["outcome"] == "success":
                args.practice.parent.mkdir(parents=True, exist_ok=True)
                with args.practice.open("x") as stream:
                    json.dump(practice(memory, run), stream, allow_nan=False, indent=2)
        elif args.op == "move":
            from .locomotion import COURSE, Push
            from .locomotion import move as locomote

            trial = locomote(
                args.name,
                sequence=str(COURSE) if args.sequence is None else args.sequence,
                push=Push(*args.side_push) if args.side_push else None,
                sensors=json.loads(args.sensors.read_text()) if args.sensors else None,
                seed=args.seed,
                blackout=args.blackout,
                mode=args.feedback,
                step_us=args.step_us,
            )
            trial.save(args.output)
            result = trial.report["weftlark"]
        elif args.op == "balance":
            import numpy as np

            from .gate import series_digest
            from .locomotion import replay_control

            request = json.loads((args.folder / "request.json").read_text())
            with np.load(args.folder / "sensors.npz", allow_pickle=False) as raw:
                states, actions = replay_control(request, raw)
                result = dict(
                    samples=len(states["observed_qpos"]),
                    optical_updates=int(np.count_nonzero(raw["optical_ns"] >= 0)),
                    states_sha256=series_digest(states),
                    requests_sha256=series_digest({"request": actions["request"]}),
                )
            if args.output:
                with args.output.open("xb") as destination:
                    np.savez(destination, **states, **actions)
        elif args.op == "course":
            from .ground import course

            run = course(args.name, step_us=args.step_us, ablate=args.ablate)
            run.save(args.output)
            result = run.report["weftlark"]
        else:
            result = replay(args.folder, args.receiver)
    except (KeyError, ValueError, TypeError, ArithmeticError, OSError, EOFError, ControlError) as exc:
        if args.op in ("course", "adapt", "move") and hasattr(exc, "execution"):
            path = record_rejection(args.output, exc, exc.execution.manifest["request"])
            parser.error(f"{exc} (see {path})")
        parser.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False, ensure_ascii=False))
    if (
        args.op not in ("replay", "identify", "balance", "reconstruct")
        and result["outcome"] != "success"
    ):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
