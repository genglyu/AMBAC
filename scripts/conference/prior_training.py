"""Supervised practice on a separate population of public single-arm models.

The labels are outcomes of model rollouts only. They are not measurements of
the controlled machine, authority to execute, or target scores from the tests.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.authority import DIRECTIONS
from ambac.twin.build import write
from ambac.twin.control.adaptive.body import calibrated, scene_body
from ambac.twin.control.adaptive.excitation import probes
from ambac.twin.control.adaptive.identify import Estimate
from ambac.twin.control.adaptive.neighbour import neighbours
from ambac.twin.control.adaptive.path import PathBook
from ambac.twin.control.adaptive.rehearse import attempt
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.ms_trim import FLIGHT
from scripts.conference import optical
from scripts.conference.media import ROOT, read

SEED = 20280509


def settings():
    # The test cases are sampled independently. No measured test trajectory
    # or sensor seed is available to this job.
    rng = np.random.default_rng(SEED)
    for k in range(600):
        vehicle = ("ball", "zeong", "oggo")[k % 3]
        side = ("left_arm", "right_arm", "left_arm", "right_arm", "loaded")[(k // 3) % 5]
        u = rng.normal(size=3)
        if side == "loaded":
            scene = dict(
                limbs={"left_arm": "missing"},
                attachment=dict(kind="rigid", mass_kg=float(rng.uniform(200, 2800))),
            )
        else:
            scene = dict(
                limbs={side: "missing"}, loss=dict(body="hull", fraction=float(rng.uniform(0.04, 0.19)))
            )
        yield dict(
            id=k,
            vehicle=vehicle + FLIGHT[vehicle][0],
            direction=(u / np.linalg.norm(u)).tolist(),
            model=scene,
        )


@lru_cache(maxsize=1)
def book():
    return PathBook.read(optical.BOOK, strokes=optical.STROKES, anticipate=True, interleave=True)


def model_task(record):
    m = record["model"]
    name = record["vehicle"]
    nominal = calibrated(name)
    b = scene_body(name, Rotation.identity(), m)
    ix = np.array([nominal.names.index(j) for j in b.names])
    # These are open-loop probes in an isolated model, with exact encoder
    # states for labeling. Evaluation repeats the survey with noisy sensors.
    for pulse in probes(nominal):
        x = b.step(pulse[ix])
    return Estimate(
        b,
        ix,
        dict(
            missing=list(m["limbs"]),
            loss_fraction=m.get("loss", {}).get("fraction", 0.0),
            payload_kg=b.payload,
        ),
    ), x


def rehearse_all(record):
    e, x = model_task(record)
    u = np.array(record["direction"])
    target = Rotation.from_rotvec(30 * u, degrees=True)
    lib = book()
    first = int(np.argmax(DIRECTIONS @ u))
    info = []
    for index in [first, *neighbours(lib.strokes, e, u)]:
        path, summary = lib.suggest(e, x, target, None, DIRECTIONS[index])
        row = dict(index=index, choice=digest(summary), accepted=False, reviews=[])
        info.append(row)
        if path is None:
            row["skipped"] = summary["skipped"]
            continue
        residual = min(
            z["error_deg"] + 180 * max(z["gap_deficit_m"] - 0.0005, 0) for z in summary["corrections"]
        )
        if index != first and residual > 0.1:
            row["skipped"] = "shape_residual"
            continue
        for motion in (path, path.slower(x)):
            if motion is None:
                continue
            result = attempt(e.body, x, target, motion, None)
            row["reviews"].append(
                dict(name=motion.name, outcome=result["outcome"], forecast=digest(result))
            )
            if result["outcome"] == "success":
                row.update(accepted=True, cutoff_s=result["metrics"]["cutoff_s"])
                break
    return info


def process(task):
    directory, inputs, row = task
    p = directory / f"{row['id']:04d}.json"
    if p.exists():
        saved = read(p)
        if saved["inputs"] != inputs or saved["sample"] != row:
            raise ValueError("Changed training model")
        return saved
    result = rehearse_all(row)
    item = dict(inputs=inputs, sample=row, trials=result)
    write(p, item)
    print(row["id"], row["vehicle"], sum(r["accepted"] for r in result), flush=True)
    return item


def context():
    paths = [
        ROOT / "ambac/twin/control/adaptive" / (s + ".py")
        for s in (*optical.SOURCES, "neighbour", "excitation")
    ]
    paths.extend([Path(__file__), optical.BOOK, optical.STROKES])
    return dict(
        seed=SEED,
        engine=mj.__version__,
        numpy=np.__version__,
        inputs={p.name: file_digest(p) for p in paths},
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("destination", type=Path)
    p.add_argument("--workers", type=int, default=1)
    args = p.parse_args()
    args.destination.mkdir(exist_ok=True, parents=True)
    header = context()
    jobs = [(args.destination, digest(header), row) for row in settings()]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(process, jobs))
    write(args.destination / "study.json", dict(**header, results=rows))


if __name__ == "__main__":
    main()
