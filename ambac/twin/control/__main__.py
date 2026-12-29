"""Read-only checks. Neither subcommand creates an execution or advances a plant."""

import argparse
import json
from pathlib import Path

from .archive import check_pair
from .gate import ControlError, replay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="op", required=True)
    archive = commands.add_parser("archive", help="Check a 40 ms paired contact recovery record")
    archive.add_argument("folder", type=Path)
    audit = commands.add_parser("replay", help="Compare a saved execution with a fresh receiver")
    audit.add_argument("folder", type=Path)
    audit.add_argument("--receiver", type=Path)
    args = parser.parse_args()
    try:
        if args.op == "archive":
            result = check_pair(args.folder)
        else:
            result = replay(args.folder, args.receiver)
    except (KeyError, ValueError, TypeError, OSError, EOFError, ControlError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False, ensure_ascii=False))
    if args.op == "archive" and result["outcome"] != "success":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
