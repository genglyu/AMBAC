"""Re-try all failed and late 30-degree turns with an equal proposal count.

Compare three new random initializations and three successful shapes from
other axes. Nothing from one retry enters the next. The count is matched,
not the number of optimizer iterations or processor time.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from ambac.twin.authority import DIRECTIONS
from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.design_data import ORDER
from ambac.twin.fleet import catalogue_digest
from scripts.conference.sphere import trial

SEEDS = (0, 2, 3)


def donors(index, pool):
    """Rank distinct donor axes. Swapping the arms is only an initialization.

    Reflection across the sagittal plane acts on axial vectors by det(S)*S.
    Full dynamics are solved again, even for exactly mirrored directions.
    """
    target = DIRECTIONS[index]
    options = []
    for i in pool:
        if i == index:
            continue
        source = DIRECTIONS[i]
        original = float(target @ source)
        reflected = float(target @ (source * [-1, 1, -1]))
        options.append((max(original, reflected), i, reflected > original))
    return sorted(options, key=lambda x: (-round(x[0], 10), x[2], x[1]))[: len(SEEDS)]


def prepare(source, output):
    path = source / "sphere.json"
    data = json.loads(path.read_text())
    if data.get("catalogue_sha256") != catalogue_digest():
        raise ValueError("Different installed models")
    if data["angle_deg"] != 30 or data["deadline_s"] != 18:
        raise ValueError("Different task")
    initial = {(r["vehicle"], r["axis"]): r for r in data["results"]}
    if len(initial) != len(data["results"]) or set(initial) != {
        (k, i) for k in ORDER for i in range(len(DIRECTIONS))
    }:
        raise ValueError("Expected all 130 direction trials")
    bank = {}
    for (k, i), r in initial.items():
        if (
            not np.allclose(r["direction"], DIRECTIONS[i], rtol=0, atol=1.0e-9)
            or r["reserve"] != 0.01
            or (k in ("zeong", "ball", "oggo") and r["recipe"]["seed"] != 1)
        ):
            raise ValueError("Wrong warm-start calibration")
        if r["passed"] and k in ("zeong", "ball", "oggo"):
            controls = json.loads((source / f"{k}-{i:02d}.controls.json").read_text())
            if digest(controls) != r["controls"]:
                raise ValueError("Modified warm start")
            bank.setdefault(k, {})[i] = np.asarray(controls["offsets_rad"])
    tasks = []
    for (k, i), r in initial.items():
        if r["on_time"]:
            continue
        nearest = donors(i, bank[k])
        if len(nearest) != len(SEEDS):
            raise ValueError("Incomplete memory")
        for rank, (seed, (sim, j, mirror)) in enumerate(zip(SEEDS, nearest, strict=True)):
            x = bank[k][j]
            if x.shape != (r["recipe"]["knots"], 6):
                raise ValueError("Not a registered arm pair")
            if mirror:
                x = np.column_stack((x[:, 3:], x[:, :3]))
            meta = dict(donor=j, controls=initial[k, j]["controls"], mirror=mirror, similarity=sim)
            for mode in ("random", "memory"):
                folder = output / f"{mode}-{rank}"
                folder.mkdir(exist_ok=True, parents=True)
                mode_seed = seed if mode == "random" else None
                mode_x = None if mode == "random" else x
                info = None if mode == "random" else meta
                tasks.append(((folder, k, i, None, mode_seed), mode_x, mode, rank, info))
    return initial, tasks


def forecast(task):
    inputs, start, mode, rank, parent = task
    r = trial(inputs, start)
    return dict(strategy=mode, rank=rank, parent=parent, **r)


def score(initial, forecasts):
    summary = {}
    for k in ORDER:
        cases = [v for (key, _), v in initial.items() if k == key]
        count = sum(not r["on_time"] for r in cases)
        if count == 0:
            continue
        local = dict(
            retried=count, previously_passed=sum(r["passed"] and not r["on_time"] for r in cases)
        )
        for m in ("random", "memory", "either"):
            group = [v for v in forecasts if v["vehicle"] == k and m in ("either", v["strategy"])]
            local[m] = dict(
                trials=len(group),
                passed=len({r["axis"] for r in group if r["passed"]}),
                on_time=len({r["axis"] for r in group if r["on_time"]}),
                newly_solved=len(
                    {r["axis"] for r in group if r["passed"] and not initial[k, r["axis"]]["passed"]}
                ),
                wall_sum_s=sum(r["wall_s"] for r in group),
            )
        summary[k] = local
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--source", type=Path, required=True)
    p.add_argument("--workers", type=int, default=1)
    a = p.parse_args()
    initial, tasks = prepare(a.source, a.output)
    with ProcessPoolExecutor(a.workers) as pool:
        forecasts = list(pool.map(forecast, tasks))
    summary = score(initial, forecasts)
    write(
        a.output / "practice.json",
        dict(
            catalogue_sha256=catalogue_digest(),
            method=file_digest(Path(__file__)),
            source=file_digest(a.source / "sphere.json"),
            summary=summary,
            results=forecasts,
        ),
    )
    print(summary)


if __name__ == "__main__":
    main()
