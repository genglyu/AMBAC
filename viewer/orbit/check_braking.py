"""Compare the automatic low-speed controller with the preceding five-model build."""

import argparse
import random
import subprocess
from concurrent.futures import ThreadPoolExecutor
from itertools import combinations, product
from math import hypot
from pathlib import Path
from statistics import mean, median
from tempfile import TemporaryDirectory

from .check_handling import ROOT, inputs, read, reference_source, save
from .check_paths import check_paths
from .qualify import FLEET, HERE, sha

REFERENCE = "dd067ea3e7a4baf5546505b45154f0be27546974"
SEED = 66821
VEHICLES = ("ball", "oggo")
AXES = (("forward", "back"), ("left", "right"), ("up", "down"))


# The 26 shift chords, 12 rated launches and 12 coasting velocities use
# identical scripts for both vehicles. No previous pilot is assumed to
# have reached the same speed after an over-rated launch.
RETURN_SEEDS = (351078, 679392, 908971)


def returns(seed):
    rng = random.Random(seed)
    axes = (*AXES[:2], ("down", "up"))
    cases = [
        dict(actions=[x for x in combo if x], ticks=rng.randrange(460, 1260), fast=True, burst=True)
        for combo in product(*[(None, *axis) for axis in axes])
        if any(combo)
    ]
    for action in sum(axes, ()):
        for fast in (True, False):
            cases.append(
                dict(
                    actions=[action],
                    ticks=rng.randrange(260, 1150) if fast else rng.randrange(630, 1600),
                    fast=fast,
                    burst=False,
                )
            )
    for speed in (0.08, 0.2, 0.45, 0.7, 1, 1.5, 2, 3, 5, 9, 12, 25):
        v = [rng.gauss(0, 1) for _ in range(3)]
        cases.append(
            dict(actions=[], ticks=0, fast=False, burst=True, speed=[x * speed / hypot(*v) for x in v])
        )
    return cases


def return_summary(group):
    passed = [r for r in group if r["accepted"] and not r["faults"]]
    entries = [r["entry_s"] for r in passed if r["entry_s"] is not None]
    return dict(
        requests=len(group),
        accepted=len(passed),
        in_range_throughout=sum(r["stayed"] for r in passed),
        timed=len(entries),
        mean_s=mean(entries) if entries else None,
        max_s=max(entries, default=None),
        max_distance_m=max(r["peak"] for r in group),
        max_initial_speed_m_s=max(r["initial"] for r in group),
        over_rated_ticks=sum(r["excess"] for r in group),
        faults=sum(r["faults"] for r in group),
    )


def trials():
    rng = random.Random(SEED)
    tests = []
    for action, fast in product(sum(AXES, ()), (False, True)):
        for target in (
            [0.015, 0.12, 0.30, 0.50, 0.83, 0.08, 0.39] if action == "forward" else [0.08, 0.39]
        ):
            tests.append(dict(split="known", actions=[action], boost=fast, target=target))
    for action, fast in product(sum(AXES, ()), (False, True)):
        for a, b in ((0.035, 0.235), (0.425, 0.705)):
            tests.append(
                dict(split="single", actions=[action], boost=fast, target=round(rng.uniform(a, b), 6))
            )
    for x, y in combinations(AXES, 2):
        for a, b, fast in product(x, y, (False, True)):
            tests.append(
                dict(
                    split="chord", actions=[a, b], boost=fast, target=round(rng.uniform(0.055, 0.69), 6)
                )
            )
    return tests


def switches(key, phase):
    starts = {
        "ball": (("back", False), ("right", True), ("up", False)),
        "oggo": (("left", True), ("forward", True), ("down", True)),
    }
    fractions = (0.001, 0.04, 0.12, 0.25, 0.35, 0.50, 0.58, 0.68, 0.71, 0.76, 0.92, 0.99)
    commands = ("forward", "rollLeft", "gaze", "pure", "hold", "park")
    return [
        dict(action=a, boost=fast, phase=phase, fraction=f, command=c)
        for (a, fast), f, c in product(starts[key], fractions, commands)
    ]


def success(result):
    return result["held"] is not None and not result["faults"]


def score(rows):
    active = [r for r in rows if not r.get("reason")]
    shared = [r for r in active if success(r["before"]) and success(r["after"])]
    result = dict(
        requests=len(rows),
        released=len(active),
        reference=sum(success(r["before"]) for r in active),
        current=sum(success(r["after"]) for r in active),
        used_profile=sum(bool(r["after"]["profiles"]) for r in active),
        matched=len(shared),
        faster=sum(r["after"]["held"] < r["before"]["held"] for r in shared),
        slower=sum(r["after"]["held"] > r["before"]["held"] for r in shared),
    )
    if shared:
        summary = {}
        for k in ("held", "first", "distance", "residual", "impulse", "work"):
            paired = [r for r in shared if all(r[side][k] is not None for side in ("before", "after"))]
            values = [[r[side][k] for r in paired] for side in ("before", "after")]
            if paired:
                summary[k] = dict(
                    pairs=len(paired),
                    mean=list(map(mean, values)),
                    median=list(map(median, values)),
                    maximum=list(map(max, values)),
                    increased=sum(b > a + 1e-7 for a, b in zip(*values, strict=True)),
                )
        result["paired"] = summary
    return result


def evaluate(model, out, jobs):
    out.mkdir(parents=True)
    (out / "poses").mkdir()
    sig = inputs(model)

    def run(task):
        key, group, cases = task
        name = key + "-" + group
        goals = out / (name + "-in.json")
        result = out / (name + ".json")
        save(goals, cases)
        subprocess.run(
            ["node", HERE / "check_braking.mjs", model, key, group, goals, baseline, result],
            cwd=ROOT,
            check=True,
        )
        observed = read(result)
        assert observed["key"] == key and observed["group"] == group
        rows = observed["rows"]
        assert len(rows) == len(cases)
        print(name, len(rows), flush=True)
        return [
            dict(vehicle=key, group=group, **test, **row) for test, row in zip(cases, rows, strict=True)
        ]

    directions = [
        dict(actions=[a for a in combination if a], boost=boost)
        for combination in product(*[(None, *axis) for axis in AXES])
        if any(combination)
        for boost in (False, True)
    ]
    work = [(key, "directions", directions) for key in FLEET]
    for key in VEHICLES:
        work.append((key, "rated", trials()))
        for phase in ("approach", "recovery"):
            work.append((key, "switch-" + phase, switches(key, phase)))
        for seed in RETURN_SEEDS:
            tests = returns(seed)
            for i in range(5):
                work.append((key, f"return-{seed}-{i}", tests[i::5]))
    with TemporaryDirectory(dir=out) as folder:
        baseline = reference_source(folder, REFERENCE)
        for path in baseline.glob("*.json"):
            assert sha(path) == sig["scripts"][path.name]
        with ThreadPoolExecutor(max_workers=jobs) as pool:
            all_rows = [r for batch in pool.map(run, work) for r in batch]
    assert sig == inputs(model)
    geometry = check_paths(out / "poses", ("rx78", "zaku"), jobs, minimum=52)
    collisions = [k for k, v in geometry.items() if v["collisions"]]
    assert not collisions, collisions
    timing = [r for r in all_rows if "split" in r]
    changes = [r for r in all_rows if "phase" in r]
    launches = [r for r in all_rows if r["group"] == "directions"]
    positions = [r for r in all_rows if r["group"].startswith("return-")]

    def launched(r):
        return r["first"] is not None and r["along"] >= 0.05 and not r["faults"]

    def accepted(r):
        return (
            not (r["faults"] or r["stale"])
            and r["travel"] <= 1e-7
            and max(r["rate"], r["accel"]) <= 1 + 1e-6
        )

    def direction_summary(group):
        before = [r["previous"] for r in group]
        matched = [r for r in group if launched(r) and launched(r["previous"])]
        return dict(
            requests=len(group),
            projected=sum(map(launched, group)),
            reference_projected=sum(map(launched, before)),
            within_20_percent=sum(launched(r) and r["within"] for r in group),
            reference_within=sum(launched(r) and r["within"] for r in before),
            gained=sum(r["within"] and not r["previous"]["within"] for r in matched),
            lost=sum(r["previous"]["within"] and not r["within"] for r in matched),
            matched=len(matched),
            first_mean_s=[
                mean(r["previous"]["first"] for r in matched),
                mean(r["first"] for r in matched),
            ],
            reached_mean_s=[
                mean(r["previous"]["reached"] for r in matched),
                mean(r["reached"] for r in matched),
            ],
            first_peak_s=max((r["first"] for r in group if launched(r)), default=None),
        )

    scores = {}
    for label in ("known", "single", "chord", "new"):
        rows = [r for r in timing if (r["split"] != "known" if label == "new" else r["split"] == label)]
        scores[label] = score(rows)
    result = {
        "reference": REFERENCE,
        "reference_tables": "current URDF, shared motion libraries",
        "input": sig,
        "seed": SEED,
        "units": {
            "held": "s",
            "first": "s",
            "distance": "m",
            "residual": "m/s",
            "impulse": "N s",
            "work": "J",
        },
        "order": ["reference", "current"],
        "scores": scores,
        "geometry": dict(
            paths=len(geometry),
            frames=sum(v["frames"] for v in geometry.values()),
            contacts=len(collisions),
        ),
        "ordinary_flight": dict(
            requests=len(timing),
            changed_departure=sum("actual" in r for r in timing),
            settled=sum(
                success(r["actual"]["result"] if "actual" in r else r.get("after", {"held": None}))
                for r in timing
            ),
        ),
        "directions": {
            key: direction_summary(group)
            for key in FLEET
            if (group := [r for r in launches if r["vehicle"] == key])
        },
        "position_hold": {
            label: dict(
                seed=seed,
                vehicles={
                    key: return_summary(
                        [
                            r
                            for r in positions
                            if r["vehicle"] == key and r["group"].startswith(f"return-{seed}-")
                        ]
                    )
                    for key in VEHICLES
                },
            )
            for label, seed in zip(("development", "regression", "holdout"), RETURN_SEEDS, strict=True)
        },
        "switches": {
            phase: dict(
                total=len(group),
                passed=sum(map(accepted, group)),
                rate_max=max(r["rate"] for r in group),
                accel_max=max(r["accel"] for r in group),
            )
            for phase in ("approach", "recovery")
            if (group := [r for r in changes if r["phase"] == phase])
        },
        "excluded": [r for r in timing if r.get("reason")],
        "failures": [
            r
            for r in timing
            if "after" not in r
            or not success(r["after"])
            or ("actual" in r and not success(r["actual"]["result"]))
            or ("before" in r and not success(r["before"]))
        ]
        + [r for r in changes if not accepted(r)]
        + [r for r in launches if not launched(r)]
        + [r for r in positions if r["faults"] or r["excess"] or not r["accepted"]],
    }
    save(out / "braking.json", result)
    print("Excluded", len(result["excluded"]), "failures", len(result["failures"]))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--jobs", type=int, default=6)
    args = parser.parse_args()
    evaluate(args.model.resolve(), args.out.resolve(), args.jobs)


if __name__ == "__main__":
    main()
