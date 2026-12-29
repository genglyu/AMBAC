"""Regenerate the pre-integration baseline from saved inputs using a separate source checkout.

Use PYTHONPATH to select the baseline package. Never run this with an output
inside the original archive.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import ambac
from ambac.twin.state_study import Trial, trial


def baseline(folder, dest):
    def read(name):
        return json.loads((folder / name).read_text())

    case = Trial(
        folder.name,
        "baseline",
        "from-file",
        read("input.json"),
        read("disable.json"),
        main_delay_s=read("feedback.json").get("main_delay_s", 0.0),
    )
    return trial(case, root=dest, save_series=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    source = args.source.resolve()
    dest = args.output.resolve()
    package = Path(ambac.__file__).parent
    folders = sorted(p.parent for p in source.glob("*/input.json"))
    if (package / "twin/control").exists():
        parser.error("Select the pre-integration package in PYTHONPATH")
    if not folders or args.workers < 1 or dest.is_relative_to(source):
        parser.error("Need saved inputs, an external destination and at least one worker")
    dest.mkdir(parents=True)
    print("Baseline", package, flush=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(partial(baseline, dest=dest), folders))
    print(len(rows), sum(r["passed"] for r in rows))
    if not all(r["passed"] for r in rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
