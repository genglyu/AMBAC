"""Diagnose deadline failures without rewriting primary results."""

import argparse
from concurrent.futures import ProcessPoolExecutor

from .ms_holdout import packet
from .ms_placement import OUT as BRACKET
from .ms_placement import cases, prepare
from .ms_trials import FOLDER, archive, load, read
from .ms_trials import OUT as PAIRED
from .state_study import trial, write_rows

OUT = FOLDER / "followup"


def retry(task):
    kind, row = task
    if kind == "unmask":
        t = prepare(next(spec for spec in cases() if spec.name == row["id"]), kind)
    elif kind in ("holdout", "validation"):
        t = packet(row["family"], row["stream"])
    else:
        t = load(next(r for r in archive() if r["id"] == row["id"]), kind)
    data = trial(t, root=OUT / kind, timeout=90.0, save_series=kind == "unmask")
    data.update(source=kind, primary_reason=row["reason"], timeout_s=90.0)
    return data


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=4)
    group = cli.add_mutually_exclusive_group()
    group.add_argument(
        "--validation", action="store_true", help="Run the independent deadline extensions separately"
    )
    group.add_argument(
        "--placement", action="store_true", help="Check the Ball posture experiment separately"
    )
    opts = cli.parse_args()
    paths = (
        (("validation", FOLDER / "validation" / "summary.json"),)
        if opts.validation
        else (
            ("holdout", FOLDER / "holdout" / "summary.json"),
            *(
                (name, PAIRED / (name + ".json"))
                for name in ("corrected_old", "corrected_ports", "corrected_matched", "corrected")
            ),
        )
    )
    if opts.placement:
        paths = (("unmask", BRACKET / "unmask.json"),)
    jobs = [
        (kind, row)
        for kind, path in paths
        for row in read(path)
        if not row["passed"] and "Timeout" in row["reason"]
    ]
    OUT.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(opts.workers) as pool:
        rows = list(pool.map(retry, jobs))
    if rows:
        write_rows(
            "unmask" if opts.placement else "validation" if opts.validation else "summary", rows, OUT
        )
    print("passed by 90s", sum(r["passed"] for r in rows), "/", len(rows))


if __name__ == "__main__":
    main()
