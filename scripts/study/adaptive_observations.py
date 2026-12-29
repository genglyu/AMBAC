"""Cross arm loss with independent sensor noise levels for one frozen memory."""

import argparse
import json
from collections import Counter
from copy import deepcopy
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from scripts.study.adaptive_control import FAMILIES, example, measure

NOISE = dict(angle_rad=1e-6, position_m=1e-5, accel_m_s2=2e-5)
SCALES = (0, 1, 10)


def crossed(seed, count):
    """Use the same job, continuous loss, scene and noise draw for all six cells."""
    rng = np.random.default_rng(seed)
    for family in FAMILIES:
        for i in range(count):
            case = example(rng, family, i, False)
            case["scene"].pop("limbs", None)
            block = digest([case["job"], case["scene"], case["seed"]])
            for missing in (False, True):
                for factor in SCALES:
                    trial = deepcopy(case)
                    if missing:
                        trial["scene"]["limbs"] = {"left_arm": "missing"}
                    trial["noise"] = {k: v * factor for k, v in NOISE.items()} if factor else {}
                    trial["group"] = digest({k: trial[k] for k in ("job", "scene")})
                    yield trial | dict(block=block, missing=missing, factor=factor)


def summarize(rows):
    summaries = []
    for missing in (False, True):
        for factor in SCALES:
            cell = [r for r in rows if r["missing"] == missing and r["factor"] == factor]
            estimates = [r for r in cell if "model_correct" in r]
            objects = [r for r in estimates if r["family"] in ("rigid", "push", "cable")]
            summaries.append(
                dict(
                    missing=missing,
                    factor=factor,
                    count=len(cell),
                    outcomes=dict(Counter(r["outcome"] for r in cell)),
                    measured=len(estimates),
                    models_correct=sum(r["model_correct"] for r in estimates),
                    parts_correct=sum(r["part_correct"] for r in estimates),
                    max_com_error_m=max((r["com_error_m"] for r in estimates), default=None),
                    objects=len(objects),
                    max_object_mass_error=max((r["mass_error_fraction"] for r in objects), default=None),
                )
            )
    return dict(
        cells=summaries,
        events=sum(r["events"] for r in rows),
        writes=sum(r["writes"] for r in rows),
        monitored_outcomes=dict(Counter(r["outcome"] for r in rows)),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--frozen", type=Path, required=True, help="Practice and holdout study directory"
    )
    parser.add_argument("--peer", type=Path, action="append", default=[])
    parser.add_argument("--count", type=int, default=8)
    parser.add_argument("--seed", type=int, default=20261231)
    args = parser.parse_args()
    if args.count < 1:
        parser.error("Need at least one independent case per family")
    frozen = json.loads((args.frozen / "candidate.json").read_text())
    previous = json.loads((args.frozen / "plan.json").read_text())
    prior = {c["group"] for subset in previous["conditions"].values() for c in subset}
    trials = list(crossed(args.seed, args.count))
    unique = {t["group"] for t in trials}
    if len(unique) * len(SCALES) != len(trials) or unique & prior:
        raise ValueError("Reused scenario in the observation test")
    folder = args.output
    folder.mkdir(parents=True)
    write(
        folder / "plan.json",
        dict(
            seed=args.seed,
            memory=digest(frozen),
            conditions=trials,
            method=file_digest(Path(__file__)),
            peers=[str(p) for p in args.peer],
        ),
    )
    results = []
    release = None
    for i, trial in enumerate(trials):
        dest = folder / f"trial-{i:03d}"
        report, row = measure(trial, "memory", dest, args.peer, memory=frozen)
        row.update({k: trial[k] for k in ("block", "missing", "factor")})
        if report is not None:
            behavior = report.execution.manifest["simulation_preflight"]["release"]
            if release is None:
                release = behavior
            if behavior != release:
                raise ValueError("Release changed during trial")
            model = report.report["estimate"]
            row.update(part_correct=model["part"] == trial["scene"]["loss"]["body"])
        write(dest / "row.json", row)
        print(
            i,
            trial["family"],
            trial["missing"],
            trial["factor"],
            row["outcome"],
            row["reason"],
            flush=True,
        )
        results.append(row)
    if len({r["run"] for r in results}) != len(trials):
        raise ValueError("Duplicate execution")
    result = summarize(results)
    write(folder / "runs.json", results)
    write(folder / "result.json", result)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
