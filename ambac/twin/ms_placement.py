"""Paired RCS-only Ball tests. Separate port placement from arm guidance.

The bracket is a design hypothesis. It carries two existing attitude jets
at the measured bottom edge of the stationary bearings. No additional
thrust, articulation, valve or propellant is granted to the controller.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy

from .build import write
from .ms_holdout import packet
from .ms_model import FOLDER
from .ms_trials import archive, load, read
from .state_study import trial, write_rows

OUT = FOLDER / "placement"
VARIANTS = ("baseline", "bracket", "unmask_one", "unmask")
GUIDANCE = ("unmask", "replan", "balanced")
EXTENDED = FOLDER / "guidance"
PORTS = ("rcs_aux_28", "rcs_aux_29")


def cases(end=100):
    for r in archive():
        if r["key"] == "ball" and r["supply"] == "rcs":
            yield load(r, "corrected_matched")
    # Streams 60..99 are a distinct, unopened replication set.
    for i in range(20, end):
        t = packet("ball", i)
        # The main valves cannot fire under the RCS-only supply.
        if i % 4 == 2:
            t.events = {}
        yield t


def prepare(t, variant):
    t = deepcopy(t)
    t.job["state"]["vehicle"] = "ball_ms" if variant == "baseline" else "ball_ms_bracket"
    t.job["options"].update(
        supply="rcs", posture="free" if variant in ("baseline", "bracket") else variant
    )
    return t


def run(args):
    variant, spec, out = args
    t = prepare(spec, variant)
    root = out / variant
    folder = root / t.name
    try:
        row = trial(t, root=root, save_series=True)
    except (ArithmeticError, ValueError) as e:
        row = dict(
            id=t.name,
            group=t.group,
            key=t.job["state"]["vehicle"],
            case=t.fault,
            passed=False,
            reason="input: " + str(e),
        )
    sample = "archive"
    if "_fresh_" in t.name:
        sample = "fresh" if int(t.name[-3:]) < 60 else "replication"
        if int(t.name[-3:]) >= 100:
            sample = "independent"
    row.update(variant=variant, sample=sample)
    if row["passed"]:
        a = read(folder / "feedback.json")
        s = a.get("posture_search", {})
        row.update(
            exposed=" ".join(s.get("exposed", [])),
            checked=s.get("checked", 0),
            searched=bool(s.get("target_deg")),
            search_ms=s.get("search_ms", 0.0),
        )
        if out == EXTENDED:
            updates = s.get("updates", [])
            row.update(
                paired=bool(s.get("paired")),
                rechecks=len(updates),
                replans=sum(u["changed"] for u in updates),
                worst_recheck_ms=max([0.0] + [u["ms"] for u in updates]),
            )
    write(folder / "status.json", row)
    return row


def summarize(variants, specs, out):
    for variant in variants:
        rows = [read(out / variant / t.name / "status.json") for t in specs]
        write_rows(variant, rows, out)
        for sample in ("archive", "fresh", "replication", "independent"):
            sel = [r for r in rows if r["sample"] == sample]
            if not sel:
                continue
            print(variant, sample, sum(r["passed"] for r in sel), "/", len(sel))
            for r in sel:
                if not r["passed"]:
                    print(" ", r["id"], r["reason"][:120])


def complete(variant, spec, out):
    """Resume an interrupted run on the same code and configuration."""
    folder = out / variant / spec.name
    task = prepare(spec, variant)
    try:
        status = read(folder / "status.json")
        if status.get("variant") != variant or read(folder / "input.json") != task.job:
            return False
        if read(folder / "disable.json") != {str(k): val for k, val in task.events.items()}:
            return False
        return not status["passed"] or all(
            (folder / n).is_file()
            for n in ("flight.npz", "request.json", "feedback.json", "refined.json")
        )
    except (FileNotFoundError, json.JSONDecodeError):
        return False


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=8)
    cli.add_argument(
        "--guidance",
        action="store_true",
        help="Compare response to observed valve loss, including new streams 100..159",
    )
    cli.add_argument("--variants", choices=sorted(set(VARIANTS + GUIDANCE)), nargs="+")
    cli.add_argument("--summarize", action="store_true")
    cli.add_argument("--reuse", action="store_true", help="Resume unchanged experiment")
    a = cli.parse_args()
    variants = GUIDANCE if a.guidance else VARIANTS
    if a.variants:
        if not set(a.variants) <= set(variants):
            cli.error("Select variants from the chosen experiment")
        variants = a.variants
    out = EXTENDED if a.guidance else OUT
    specs = list(cases(160 if a.guidance else 100))
    if not a.summarize:
        with ProcessPoolExecutor(a.workers) as pool:
            list(
                pool.map(
                    run,
                    [
                        (v, t, out)
                        for t in specs
                        for v in variants
                        if not a.reuse or not complete(v, t, out)
                    ],
                )
            )
    summarize(variants, specs, out)


if __name__ == "__main__":
    main()
