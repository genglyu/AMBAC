"""Compare fixed and responsive six-probe surveys on objects with zero radial speed."""

import argparse
import json
from collections import Counter
from copy import deepcopy
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from scripts.study.adaptive_control import example, measure
from scripts.study.adaptive_observations import NOISE, SCALES


def conditions(seed, count):
    rng = np.random.default_rng(seed)
    for family in ("push", "cable"):
        for i in range(count):
            item = example(rng, family, i, False)
            item["job"]["goal"]["force_N"] = float(rng.uniform(1200, 1900))
            item["scene"].pop("limbs", None)
            load = item["scene"]["attachment"]
            del load["speed_m_s"]
            line = np.array(load["direction"])
            lateral = np.cross(line, [0.0, 0.0, 1.0])
            lateral *= rng.choice([-1, 1]) * rng.uniform(0.25, 0.65) / np.linalg.norm(lateral)
            block = digest(item)
            for missing in (False, True):
                for motion in ("rest", "transverse"):
                    for factor in SCALES:
                        case = deepcopy(item)
                        scene = case["scene"]
                        if missing:
                            scene["limbs"] = {"left_arm": "missing"}
                        velocity = lateral if motion == "transverse" else np.zeros(3)
                        scene["attachment"]["velocity_m_s"] = velocity.tolist()
                        noise = {k: v * factor for k, v in NOISE.items()} if factor else {}
                        group = digest(dict(job=case["job"], scene=scene))
                        yield case | dict(
                            group=group,
                            block=block,
                            missing=missing,
                            motion=motion,
                            factor=factor,
                            noise=noise,
                        )


def compare(output, case, peers, memory, *, refine):
    modes = ["fixed", "memory"] + (["refined"] if refine else [])
    batch = []
    for mode in modes:
        trial, row = measure(
            case,
            mode,
            output / mode,
            peers,
            memory=memory,
            step=0.0025 if mode == "refined" else 0.005,
        )
        row.update({k: case[k] for k in ("block", "motion", "factor", "missing")})
        if trial is not None:
            commands = np.asarray([p["change_Nm"] for p in trial.observations["pulses"]]).cumsum(axis=0)
            if not np.allclose(commands.sum(axis=0), 0, rtol=0, atol=1e-7):
                raise ValueError("Unbalanced probe impulse")
            row["commands"] = commands.tolist()
        batch.append(row)
    write(output / "pair.json", batch)
    return batch


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--frozen", type=Path, required=True)
    p.add_argument("--peer", type=Path, action="append", default=[])
    p.add_argument("--count", type=int, default=8)
    p.add_argument("--seed", type=int, default=20270112)
    p.add_argument("--refine", action="store_true")
    args = p.parse_args()
    if args.count <= 0:
        p.error("Need independent cases")
    memory = json.loads((args.frozen / "candidate.json").read_text())
    plan = list(conditions(args.seed, args.count))
    groups = {c["group"] for c in plan}
    old = json.loads((args.frozen / "plan.json").read_text())["conditions"]
    if len(groups) * len(SCALES) != len(plan) or any(
        c["group"] in groups for subset in old.values() for c in subset
    ):
        raise ValueError("Unexpected reuse of experimental conditions")
    args.output.mkdir(parents=True)
    write(
        args.output / "plan.json",
        dict(
            seed=args.seed,
            memory=digest(memory),
            refine=args.refine,
            conditions=plan,
            peers=[str(p) for p in args.peer],
            method=file_digest(Path(__file__)),
        ),
    )
    rows = []
    for i, case in enumerate(plan):
        pair = compare(args.output / f"case-{i:03d}", case, args.peer, memory, refine=args.refine)
        print(
            i, case["family"], case["motion"], case["factor"], *(r["outcome"] for r in pair), flush=True
        )
        rows.extend(pair)
    if len({r["run"] for r in rows}) != len(rows):
        raise ValueError("Repeated execution")
    counts = Counter(f"{r['method']}/{r['factor']}/{r['outcome']}" for r in rows)
    totals = dict(
        counts=dict(counts),
        runs=len(rows),
        events=sum(r["events"] for r in rows),
        writes=sum(r["writes"] for r in rows),
    )
    write(args.output / "runs.json", rows)
    write(args.output / "result.json", totals)
    print(json.dumps(totals, indent=2))


if __name__ == "__main__":
    main()
