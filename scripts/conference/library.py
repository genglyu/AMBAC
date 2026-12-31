"""Extract and independently recheck the selected shape for each tested direction.

A saved set of shape coefficients is a proposed motion in the calibrated
initial condition. It carries neither observations nor execution authority.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.authority import DIRECTIONS
from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.spline_clock import Curve
from ambac.twin.control.tracking import Candidate, Oriented, evaluate
from ambac.twin.design_data import ORDER
from ambac.twin.fleet import catalogue_digest
from ambac.twin.ms_ambac import initial
from ambac.twin.pace import Timed


def read(path):
    return json.loads(path.read_text())


def gather(base, retries, extra, output):
    files = [base / "sphere.json", retries / "practice.json", extra / "expanded.json"]
    sphere, practice, enlarged = map(read, files)
    if any(r.get("catalogue_sha256") != catalogue_digest() for r in (sphere, practice, enlarged)):
        raise ValueError("Different installed models")
    if file_digest(files[0]) != practice["source"] or file_digest(files[1]) != enlarged["practice"]:
        raise ValueError("Inconsistent study stages")
    all_trials = sphere["results"] + practice["results"] + enlarged["results"]
    winners = enlarged["stages"][-1]["witness"]
    entries = {}
    for key, idx in winners.items():
        r = all_trials[idx]
        if not r["passed"] or key != f"{r['vehicle']}-{r['axis']:02d}":
            raise ValueError("Different request or rejected witness")
        if idx < len(sphere["results"]):
            folder = base
        elif "strategy" in r:
            folder = retries / f"{r['strategy']}-{r['rank']}"
        else:
            folder = extra / "{knots}-{seed}".format(**r["recipe"])
        parameters = read(folder / (key + ".controls.json"))
        if digest(parameters) != r["controls"]:
            raise ValueError("Changed trajectory coefficients")
        entries[key] = dict(index=idx, **parameters)
    if set(entries) != {f"{k}-{i:02d}" for i in range(len(DIRECTIONS)) for k in ORDER}:
        raise ValueError("Not a complete catalogue")
    result = dict(
        catalogue_sha256=catalogue_digest(),
        sources=[file_digest(f) for f in files],
        trajectories=entries,
    )
    write(output / "shapes.json", result)


def reproduce(task):
    key, i, coeff, original = task
    name = key
    params = {k: coeff[k] for k in ("offsets_rad", "clock_coefficients")}
    if (
        not original["passed"]
        or original["axis"] != i
        or original["vehicle"] != key
        or original["calibration"] != name
        or digest(params) != original["controls"]
        or not np.allclose(original["direction"], DIRECTIONS[i], atol=1e-10, rtol=0)
    ):
        raise ValueError("Wrong shape, calibration or direction")
    target = Rotation.from_rotvec(DIRECTIONS[i] * np.pi / 6)
    job, rig, ch, inv = initial(name)
    job = replace(job, target=target, bounds=dict(min_margin=0.01), search="spline")
    reference = Curve(inv, target, params["offsets_rad"])
    clock = np.array(params["clock_coefficients"])
    if not np.isfinite(clock).all() or min(clock) <= 0:
        raise ValueError("Invalid phase rate")
    motion = Oriented(Timed(reference, clock), ch.x.R, ch.x.com)
    trajectory = Candidate("ambac-spline", rig, motion, original["time_s"], 0, True, 12, {})
    residuals = {}
    for fine in (False, True):
        row, z = evaluate(job, ch, trajectory, fine=fine)
        expect = original["refined" if fine else "nominal"]
        if z["u"].any() or z["tau"][z["t"] >= trajectory.T - 1e-7].any():
            raise ArithmeticError("Thrust or driven coast")
        for k, v in expect.items():
            if k == "clearance_m":
                value = job.craft.plant.clearance(
                    reference.shape(np.linspace(0, 1, 100 * len(reference.controls) + 1))[0]
                )
            else:
                value = row[k]
            if not np.isclose(value, v, rtol=1e-7, atol=1e-8):
                raise ArithmeticError(f"Different measurement on {key}/{i}: {k} {value} vs {v}")
            residuals[k] = max(residuals.get(k, 0.0), abs(float(value - v)))
    print(key, i, trajectory.T, max(residuals.values()), flush=True)
    return residuals


def recheck(source, output, workers, only=None):
    records = read(source / "shapes.json")
    stages = [source / (s + ".json") for s in ("sphere", "practice", "expanded")]
    if records.get("catalogue_sha256") != catalogue_digest():
        raise ValueError("Different installed models")
    if records["sources"] != [file_digest(f) for f in stages]:
        raise ValueError("Review the source trials before reuse")
    trials = [r for f in stages for r in read(f)["results"]]
    winners = read(stages[2])["stages"][-1]["witness"]
    if {k: v["index"] for k, v in records["trajectories"].items()} != winners:
        raise ValueError("Recheck the complete catalogue")
    tasks = []
    for tag, coeff in records["trajectories"].items():
        if only and tag not in only:
            continue
        k, i = tag.split("-")
        tasks.append((k, int(i), coeff, trials[coeff["index"]]))
    if not tasks or (only and len(tasks) != len(only)):
        raise ValueError("Unknown turn or empty library")
    with ProcessPoolExecutor(workers) as pool:
        results = list(pool.map(reproduce, tasks))
    write(
        output / "review.json",
        dict(
            library=file_digest(source / "shapes.json"),
            catalogue_sha256=catalogue_digest(),
            method=file_digest(Path(__file__)),
            cases=len(tasks),
            only=only,
            maximum_differences={k: max(v[k] for v in results) for k in results[0]},
        ),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--collect", type=Path, nargs=3, metavar=("SPHERE", "PRACTICE", "EXPANDED"))
    p.add_argument("--check", type=Path)
    p.add_argument("--only", nargs="+")
    p.add_argument("--workers", type=int, default=1)
    a = p.parse_args()
    if bool(a.collect) == bool(a.check):
        p.error("Select exactly one operation")
    a.output.mkdir(exist_ok=True, parents=True)
    if a.collect:
        gather(*a.collect, a.output)
    else:
        recheck(a.check, a.output, a.workers, a.only)
