"""Compare full-course servo arrays on both bipeds without rewriting motion studies."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np

import ambac
from ambac.twin import ms_carry, ms_course, ms_stride
from ambac.twin.ms_carrier import CASES


def original(name, step_us, ablate):
    dt = step_us / 1e6
    if name in CASES:
        body = CASES[name]
        settings = json.loads((ms_carry.OUT / f"{name}-plan.json").read_text())
        strength, servo = ms_carry.GAINS[body.key]
        ref, gain = ms_carry.prepare(
            body,
            np.array(settings["x"]),
            np.array(settings["f"]),
            strength=strength,
            **({"weight": 0.0} if ablate else {}),
        )
    else:
        body = name
        ref, gain = ms_course.prepare(name)
        servo = ms_course.TUNING[name][1]
    return ms_stride.execute(ms_stride.vehicle(body, dt), ref, gain, dt, servo=servo)


def run(example, *, output, reference, peer):
    name, step_us, ablate = example
    tag = f"{name}-{step_us}" + ("-control" if ablate else "")
    if not reference:
        z = original(*example)
        np.savez(output / (tag + ".npz"), **z)
        print(tag, "baseline", len(z["t"]), flush=True)
        return dict(name=tag, arrays=len(z), passed=True)

    from ambac.twin.control.gate import ControlError, record_rejection, replay
    from ambac.twin.control.ground import course

    path = output / tag
    try:
        result = course(name, step_us=step_us, ablate=ablate)
        result.save(path)
        summary = result.execution.summary
        with np.load(reference / (tag + ".npz"), allow_pickle=False) as before:
            actual = result.series
            changed = sorted(set(before.files) ^ set(actual))
            changed.extend(
                k for k in before.files if k in actual and not np.array_equal(before[k], actual[k])
            )
        for receiver in peer:
            replay(path, receiver)
        row = dict(
            name=tag,
            arrays=len(actual),
            changed=changed,
            passed=(
                not changed
                and result.report["passed"]
                and summary["outcome"] == "success"
                and summary["writes"] == summary["acknowledgements"] == len(actual["t"])
            ),
            outcome=summary["outcome"],
            events=summary["events"],
            writes=summary["writes"],
            acknowledgements=summary["acknowledgements"],
            gap_m=result.report["hurdle"]["wall_gap_m"],
            travel_m=result.report["travel_m"],
            peak_deg=result.report.get("equipment", {}).get("peak_deg"),
        )
    except (ValueError, ArithmeticError, ControlError) as exc:
        record_rejection(path, exc, dict(name=tag))
        row = dict(name=tag, passed=False, error=str(exc))
    print(tag, row["passed"], row.get("error", ""), flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--reference", type=Path, help="Pre-integration .npz folder for exact comparison"
    )
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--peer", action="append", type=Path, default=[])
    args = parser.parse_args()
    package = Path(ambac.__file__).parent
    if bool(args.reference) != (package / "twin/control").exists():
        parser.error(
            "Use the original package for the baseline and the refactored package with --reference"
        )
    if args.workers < 1 or (args.reference and not args.reference.is_dir()):
        parser.error("Missing workers or reference directory")
    dest = args.output.resolve()
    dest.mkdir(parents=True)
    examples = [(name, step, False) for name in [*ms_course.KEYS, *CASES] for step in (250, 125, 500)]
    examples.extend((name, 250, True) for name in CASES)
    print("Package", package, flush=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(
            pool.map(partial(run, output=dest, reference=args.reference, peer=args.peer), examples)
        )
    totals = dict(
        cases=len(rows),
        passed=sum(r["passed"] for r in rows),
        **{
            k: sum(r.get(k, 0) for r in rows) for k in ("arrays", "writes", "acknowledgements", "events")
        },
    )
    (dest / "results.json").write_text(
        json.dumps(dict(totals=totals, cases=rows), indent=2, allow_nan=False) + "\n"
    )
    print(totals)
    if totals["passed"] != len(rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
