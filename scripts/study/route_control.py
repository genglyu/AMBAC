"""Compare selected zero-g routes and replay the final grants, preserving old runs."""

import argparse
import json
from pathlib import Path

import numpy as np

import ambac
from ambac.twin.__main__ import parser, run

CASES = {
    "pure": "--vehicle zaku --pure --goal 13 -8 3",
    "follow": "--pure --goal 17 -21 33 --next-goal 28 -12 28 --optimize-turn",
    "retry": "--vehicle zaku --length 48 --side .32 --turns 1 --gimbal 35 35 180 180",
    "transfer": "--vehicle rx78 --fixed-nozzles",
    "arrival": (
        "--vehicle zaku --variant kit --length 75.5 --turns 1 --face 35 -15 12 --stance deploy "
        "--shoulder-off --weights 1 .85 .65 --relax-time --turn-vector 3 -11 19 --reset"
    ),
    "vector": "--vehicle rx78 --length 84 --turns 2 --optimize-vector",
    "original": (
        "--vehicle zaku --variant rcs --planner baseline --fixed-nozzles --length 60 --turns 1"
    ),
}


def compare(name, flags, output, baseline, peers):
    dest = output / name
    report = run(parser().parse_args([*flags.split(), "--output", str(dest)]))
    row = dict(name=name, args=flags, passed=report["passed"])
    if baseline is None:
        return row

    from ambac.twin.control.gate import replay

    with np.load(baseline / name / "custom.npz") as old, np.load(dest / "custom.npz") as new:
        changed = sorted(set(old.files) ^ set(new.files))
        changed.extend(k for k in old.files if k in new and not np.array_equal(old[k], new[k]))
        row.update(arrays=len(new.files), changed=changed)
    check = report["weftlark"]
    for peer in peers:
        if replay(dest, peer) != check:
            raise ValueError(f"{name}: inconsistent replay")
    row.update(
        outcome=check["outcome"],
        writes=check["writes"],
        acknowledgements=check["acknowledgements"],
        events=check["events"],
        passed=report["passed"]
        and not changed
        and check["outcome"] == "success"
        and check["writes"] == check["acknowledgements"],
    )
    return row


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path)
    cli.add_argument("--reference", type=Path)
    cli.add_argument("--peer", type=Path, action="append", default=[])
    args = cli.parse_args()
    package = Path(ambac.__file__).parent
    if bool(args.reference) != (package / "twin/control").exists():
        cli.error("Supply the original package for the baseline or use --reference with the new one")
    out = args.output.resolve()
    if args.reference and out.is_relative_to(args.reference.resolve()):
        cli.error("Choose a new output outside the baseline")
    out.mkdir(parents=True)
    rows = [compare(name, flags, out, args.reference, args.peer) for name, flags in CASES.items()]
    totals = dict(
        cases=len(rows),
        passed=sum(r["passed"] for r in rows),
        **{
            k: sum(r.get(k, 0) for r in rows) for k in ("arrays", "writes", "acknowledgements", "events")
        },
    )
    (out / "results.json").write_text(
        json.dumps(dict(totals=totals, cases=rows), indent=2, allow_nan=False) + "\n"
    )
    print(totals)
    if totals["passed"] != len(rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
