"""Re-check the 18 manoeuvres and 42 perturbations under a brief-edge allowance.

A previously rejected simulation has no mechanical latch record. Reintegrate
all newly eligible cases to test latch and momentum transfer before counting.
Do not release any safety guard on physical contacts or the swept cables.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from .build import write
from .ms_turn import OUT, permits_edge, simulate, suite
from .ms_turn_stress import LOADS, STATIONS, perturb
from .state_study import write_rows


def gates(r):
    return r["route_ok"] and r["swept"]["clear"] and permits_edge(r["skin"])


def compare(args):
    key, label, archive, root = args
    path = OUT / key if label == "nominal" else OUT / "stress" / key / label
    prior = [json.loads((path / (name + ".json")).read_text()) for name in ("result", "refined")]
    strict = all(r["strict_pass"] for r in prior)
    cleared = all(gates(r) for r in prior)
    if strict and not cleared:
        raise AssertionError("A strict success should be eligible")
    attempts = []
    if cleared and not strict:
        target = root / key / label
        target.mkdir(exist_ok=True, parents=True)
        job = dict(suite()[key], plume="brief")
        if label != "nominal":
            job = perturb(job, label)
        write(target / "input.json", job)
        for before, name in zip(prior, ("result", "refined"), strict=True):
            run = simulate(
                job,
                before["step_s"],
                archive,
                target if name == "result" else None,
                label == "nominal",
            )
            for field in (
                "strict_pass",
                "duration_s",
                "total_fuel_kg",
                "cables",
                "line_properties",
                "skin",
            ):
                if run[field] != before[field]:
                    raise AssertionError(f"Unexpected change in {key}/{label}/{field}")
            write(target / (name + ".json"), run)
            attempts.append(run["brief_pass"])
        print(key, label, *attempts, flush=True)
    ex = [r["skin"]["exposure"] for r in prior if "skin" in r]
    return dict(
        id=key,
        case=label,
        strict=strict,
        rerun=bool(attempts),
        brief=bool(strict or (attempts and all(attempts))),
        max_jet_s=max((r["jet_s"] for r in ex), default=None),
        max_full_s=max((r["full_s"] for r in ex), default=None),
        max_fraction=max((r["peak_fraction"] for r in ex), default=None),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path, required=True)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--output", type=Path, default=OUT / "edge")
    a = p.parse_args()
    keys = [(k, "nominal") for k in suite()] + [(k, label) for k in STATIONS for label in LOADS]
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(compare, [(k, l, a.archive, a.output) for k, l in keys]))
    write_rows("summary", rows, a.output)
    print("Strict", sum(r["strict"] for r in rows), "brief", sum(r["brief"] for r in rows))


if __name__ == "__main__":
    main()
