"""Pair unknown elastic and velocity-dependent loads without changing the mission."""

import argparse
import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from functools import partial
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.adaptive.excitation import NPROBE
from ambac.twin.control.gate import digest, file_digest
from scripts.study.adaptive_control import measure
from scripts.study.adaptive_observations import SCALES, crossed
from scripts.study.contact_observations import conditions


def cases(seed, count, scales=SCALES, *, noise_seed=None):
    """Block by object. Keep heading, velocity, damage, goal and noise paired."""
    radial = [c for c in crossed(seed + 1, count) if c["family"] in ("push", "cable")]
    for case in [*conditions(seed, count), *radial]:
        if case["factor"] not in scales:
            continue
        case["job"]["goal"].setdefault("force_N", 1600.0)
        case.setdefault("motion", "radial")
        pair = digest([case["job"], case["scene"], case["seed"], case["factor"]])
        rng = np.random.default_rng(case["seed"] + 101)
        if noise_seed is not None:
            # Replace only measurement noise, keeping all paired conditions
            # on the same object under identical random draws.
            case["original_seed"] = case["seed"]
            stream = np.random.default_rng([noise_seed, case["seed"]])
            case["seed"] = int(stream.integers(2**31))
            pair = digest([pair, case["seed"]])
        for coefficient in (0.0, float(rng.uniform(350, 1850))):
            item = deepcopy(case)
            item["scene"]["attachment"]["damping_Ns_m"] = coefficient
            # No object or controller label becomes a request field.
            group = digest(dict(job=item["job"], scene=item["scene"]))
            yield item | dict(pair=pair, group=group)


def run(entry, *, folder, peers, memory):
    index, case, method = entry
    path = folder / f"trial-{index:03d}"
    trial, row = measure(
        case,
        method,
        path,
        peers,
        memory=memory,
        step=0.0025 if method == "refined" else 0.005,
    )
    row.update({k: case[k] for k in ("block", "pair", "factor", "motion", "missing")})
    actual = case["scene"]["attachment"]
    row.update(damped=actual["damping_Ns_m"] > 0)
    if trial is not None:
        estimate = trial.report["estimate"]
        final = trial.report["final_estimate"]
        damping = final["damping_Ns_m"]
        rest = final["neutral_length_m"]
        commands = np.cumsum([p["change_Nm"] for p in trial.observations["pulses"]], axis=0)
        if not np.allclose(commands.sum(axis=0), 0, rtol=0, atol=1e-7):
            raise ValueError("Unbalanced probe impulse")
        if not np.allclose(commands[NPROBE:], 0, rtol=0, atol=1e-7):
            raise ValueError("Nonzero torque during an extended observation")
        row.update(
            completed_with=trial.report["completed_with"],
            excitation=trial.report["excitation"],
            extra_ticks=len(commands) - NPROBE,
            precision_ms=trial.report["precision_ms"],
            replans=trial.report["replans"],
            total_decision_ms=trial.report["total_decision_ms"],
            final_stiffness_error_fraction=abs(final["stiffness_N_m"] / actual["stiffness_N_m"] - 1),
            damping_detected=estimate["damping_Ns_m"] > 0,
            final_damping_detected=damping > 0,
            damping_error_Ns_m=abs(estimate["damping_Ns_m"] - actual["damping_Ns_m"]),
            final_damping_error_Ns_m=abs(damping - actual["damping_Ns_m"]),
            stiffness_error_fraction=abs(estimate["stiffness_N_m"] / actual["stiffness_N_m"] - 1),
            final_length_error_m=abs(rest - actual["length_m"]),
            force_error_fraction=row["metrics"]["force_error_N"] / case["job"]["goal"]["force_N"],
            probe_sha256=digest(commands.tolist()),
        )
    write(path / "trial.json", row)
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--frozen", type=Path, required=True)
    p.add_argument("--peer", type=Path, action="append", default=[])
    p.add_argument("--seed", type=int, default=20270611)
    p.add_argument("--noise-seed", type=int, help="Redraw measurements on the same physical conditions")
    p.add_argument("--count", type=int, default=8)
    p.add_argument("--noise-factor", type=int, action="append", choices=SCALES)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--refine", action="store_true")
    args = p.parse_args()
    if min(args.workers, args.count) < 1:
        p.error("Need a positive number of blocks and workers")
    plan = list(cases(args.seed, args.count, args.noise_factor or SCALES, noise_seed=args.noise_seed))
    groups = {item["group"] for item in plan}
    original = json.loads((args.frozen / "plan.json").read_text())["conditions"]
    if (
        len(groups) * len(args.noise_factor or SCALES) != len(plan)
        or any(c["group"] in groups for subset in original.values() for c in subset)
        or any(c["seed"] == old["seed"] for c in plan for subset in original.values() for old in subset)
    ):
        raise ValueError("Unexpected reuse of conditions")
    memory = json.loads((args.frozen / "candidate.json").read_text())
    methods = ("memory", "refined") if args.refine else ("memory",)
    args.output.mkdir(parents=True)
    write(
        args.output / "plan.json",
        dict(
            seed=args.seed,
            noise_seed=args.noise_seed,
            memory=memory["sha256"],
            method=file_digest(Path(__file__)),
            conditions=plan,
            methods=list(methods),
            peers=[str(peer) for peer in args.peer],
        ),
    )
    entries = [(case, method) for case in plan for method in methods]
    rows = []
    execute = partial(run, folder=args.output, peers=args.peer, memory=memory)
    with ProcessPoolExecutor(args.workers) as workers:
        for row in workers.map(execute, ((i, *e) for i, e in enumerate(entries))):
            rows.append(row)
            if len(rows) % 50 == 0:
                print(len(rows), len(entries), flush=True)
    if len({r["run"] for r in rows}) != len(rows):
        raise ValueError("Repeated execution")
    counts = Counter(
        f"{r['method']}/{'damped' if r['damped'] else 'elastic'}/{r['factor']}/{r['outcome']}"
        for r in rows
    )
    totals = dict(
        counts=dict(counts),
        runs=len(rows),
        blocks=len({r["block"] for r in rows}),
        pairs=len({r["pair"] for r in rows}),
        complete=sum("damping_detected" in r for r in rows),
        replanned=sum(bool(r.get("replans")) for r in rows),
        extra_ticks=dict(Counter(r["extra_ticks"] for r in rows if "extra_ticks" in r)),
        misclassified=sum(r["damping_detected"] != r["damped"] for r in rows if "damping_detected" in r),
        final_misclassified=sum(
            r["final_damping_detected"] != r["damped"] for r in rows if "final_damping_detected" in r
        ),
        events=sum(r["events"] for r in rows),
        writes=sum(r["writes"] for r in rows),
    )
    write(args.output / "runs.json", rows)
    write(args.output / "result.json", totals)
    print(json.dumps(totals, indent=2))


if __name__ == "__main__":
    main()
