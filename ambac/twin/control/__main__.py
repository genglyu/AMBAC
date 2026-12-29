"""Run a scoped course or check a saved AMBAC simulation offline."""

import argparse
import json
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
    ground = commands.add_parser("course", help="Run a new ground simulation using saved knots")
    ground.add_argument("name", help="rx78, zaku or the name of a loaded course")
    ground.add_argument("--step-us", type=int, choices=(125, 250, 500), default=250)
    ground.add_argument(
        "--ablate", action="store_true", help="Omit direction feedback in a loaded trial"
    )
    ground.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.op == "archive":
            result = check_pair(args.folder)
        elif args.op == "course":
            from .ground import course

            run = course(args.name, step_us=args.step_us, ablate=args.ablate)
            run.save(args.output)
            result = run.report["weftlark"]
        else:
            result = replay(args.folder, args.receiver)
    except (KeyError, ValueError, TypeError, ArithmeticError, OSError, EOFError, ControlError) as exc:
        if args.op == "course" and hasattr(exc, "execution"):
            path = record_rejection(args.output, exc, exc.execution.manifest["request"])
            parser.error(f"{exc} (see {path})")
        parser.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False, ensure_ascii=False))
    if args.op != "replay" and result["outcome"] != "success":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
