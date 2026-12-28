"""Generate the verified experiment library and the offline replay dataset."""

import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path

import mujoco
import numpy as np

from .cases import cases

RESULTS = Path(__file__).resolve().parents[1] / "results"


def save_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def replay(case, run):
    """Export the poses actually observed in MuJoCo, not the requested curves."""
    a, p = run.data, case.plan
    # 400 samples per normal move, higher density for the 3 s stress tests.
    count = 400 if p.cycles == 1 else 160 * p.cycles
    ix = np.rint(np.linspace(0, case.steps, count + 1)).astype(int)
    axis = 1 if p.motion == "pitch" or p.mount == "main" else 2
    angle = a["pitch"] if axis == 1 else a["yaw"]
    second = {"wheel": 7, "pitch": 9, "platform": 8}.get(p.motion, 10)
    base = np.c_[
        angle,
        np.rad2deg(a["qvel"][:, 3 + axis]),
        a["fuel"],
        a["power"] / 1000,
        a["integral"][:, 9] / 1000,
        a["H"][:, axis] / 1000,
        a["H_trunk"][:, axis] / 1000,
        np.rad2deg(a["qpos"][:, [7, second]]),
        a["drift"],
        a["tip_acc"] / 9.80665,
        np.abs(a["tau"]).max(axis=1) / 1000,
    ]
    bodies = np.concatenate([a["body_pos"], a["body_quat"]], axis=2)
    columns = [base[ix], a["com"][ix], bodies[ix].reshape(len(ix), -1)]
    if p.mount != "off":
        columns.extend([a["jet_position"][ix], a["jet_force"][ix]])
    data = np.column_stack(columns)
    # Store a flat time-major array. The standalone viewer restores this stride.
    return dict(
        name=p.name,
        title=case.title,
        note=case.note,
        rig=case.rig,
        target=case.target,
        mount=p.mount,
        pitch=axis == 1,
        joint=p.motion,
        stats=run.stats,
        bodies=bodies.shape[1],
        stride=data.shape[1],
        count=count,
        frames=np.round(data, 6).ravel().tolist(),
    )


def worker(job):
    case, out = job
    result = case.run()
    p = case.plan
    result.stats["reverse_travel_deg"] = float(
        np.maximum(-np.sign(case.target or 1) * np.diff(result.data["yaw"]), 0).sum()
    )
    # Full resolution, unrounded states and work/impulse records for analysis.
    keep = (
        "t",
        "qpos",
        "qvel",
        "tau",
        "com",
        "com_vel",
        "H",
        "H_trunk",
        "integral",
        "yaw",
        "pitch",
        "roll",
        "jet_force",
        "jet_position",
        "kinetic",
        "tip",
        "base_acc",
        "H_error",
        "P_error",
        "energy_error",
        "gimbal",
    )
    np.savez_compressed(out / "traces" / f"{p.name}.npz", **{k: result.data[k] for k in keep})
    print(
        f"{p.name:<19} {p.duration:6.3f} s    {result.stats['yaw_deg']:10.5f} deg    "
        f"{result.stats['propellant_kg']:6.3f} kg",
        flush=True,
    )
    return replay(case, result)


def generate(out=RESULTS, jobs=4):
    inputs = list(cases())
    (out / "traces").mkdir(parents=True, exist_ok=True)
    tasks = [(c, out) for c in inputs]
    if jobs == 1:
        replays = list(map(worker, tasks))
    else:
        with ProcessPoolExecutor(max_workers=jobs) as executor:
            replays = list(executor.map(worker, tasks))
    save_csv(out / "summary.csv", [r["stats"] for r in replays])
    (out / "plans.json").write_text(
        json.dumps([asdict(c) for c in inputs], indent=2, ensure_ascii=False) + "\n"
    )
    (out / "replay.json").write_text(
        json.dumps(
            dict(engine=mujoco.__version__, cases=replays),
            ensure_ascii=False,
            separators=(",", ":"),
            allow_nan=False,
        )
    )
    print(f"All {len(inputs)} runs passed. Results in {out}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--out", type=Path, default=RESULTS)
    args = parser.parse_args()
    generate(args.out, args.jobs)
