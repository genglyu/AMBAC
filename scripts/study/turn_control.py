"""Run both original articulated models through the public command line in isolation."""

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

CASES = {
    "rest": "turn --goal 17 -21 33 --refine 0",
    "dry": "turn --goal 17 -21 33 --mode ambac --weights 0 0 1 --refine 0",
    "jets": "turn --goal 17 -21 33 --mode jets --refine 0",
    "spin": "turn --omega 2 -1 3 --goal 17 -21 33 --mode hybrid --refine 0",
    "fixed": "turn --start 30 21 84 --goal 161 -88 129 --fixed-axes --refine 0",
    "waypoints": "route --to 17 -21 33 --to 53 90 42 --refine 0",
    "origin": "origin --goal 17 -21 33 --refine 4",
    "origin_follow": "origin --goal 17 -21 33 --goal 28 -12 28 --refine 4",
}


def compare(name, flags, cfg):
    folder = cfg.output / name
    cmd = [sys.executable, "-B", "-P", "-m", "ambac", *flags.split(), "--no-html", "--out", str(folder)]
    subprocess.run(cmd, check=True, env=dict(os.environ, PYTHONPATH=str(cfg.source)))
    results = []
    for file in sorted(folder.rglob("*.npz")):
        if "weftlark" in file.relative_to(folder).parts:
            continue
        relative = file.relative_to(folder)
        with np.load(file) as after:
            changed = []
            row = dict(name=name, file=str(relative), arrays=len(after.files))
            if cfg.reference:
                from ambac.twin.control.gate import replay

                with np.load(cfg.reference / name / relative) as before:
                    changed = sorted(set(before.files) ^ set(after.files))
                    changed.extend(
                        k for k in before.files if k in after and not np.array_equal(before[k], after[k])
                    )
                journal = folder if file.name == "trace.npz" else folder / "weftlark" / file.stem
                for peer in cfg.peer or [None]:
                    s = replay(journal, peer)
                    assert s["outcome"] == "success" and s["writes"] == s["acknowledgements"]
                row.update(
                    writes=s["writes"], acknowledgements=s["acknowledgements"], events=s["events"]
                )
            row.update(changed=changed, passed=not changed)
            results.append(row)
    if not results:
        raise ValueError(f"Missing output from {name}")
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--peer", type=Path, action="append", default=[])
    args = parser.parse_args()
    args.source = args.source.resolve()
    args.output = args.output.resolve()
    if not (args.source / "ambac/__main__.py").is_file():
        parser.error("Select a source tree with the AMBAC package")
    if args.reference and args.output.is_relative_to(args.reference.resolve()):
        parser.error("Use a new output directory outside the baseline")
    args.output.mkdir(parents=True)
    rows = []
    for name, flags in CASES.items():
        print(name, flags, flush=True)
        rows.extend(compare(name, flags, args))
    totals = dict(
        commands=len(CASES),
        segments=len(rows),
        passed=sum(r["passed"] for r in rows),
        **{
            k: sum(r.get(k, 0) for r in rows) for k in ("arrays", "writes", "acknowledgements", "events")
        },
    )
    (args.output / "results.json").write_text(
        json.dumps(dict(totals=totals, cases=rows), indent=2) + "\n"
    )
    print(totals)
    if totals["passed"] != len(rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
