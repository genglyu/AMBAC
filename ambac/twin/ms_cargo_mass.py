"""Scale each measured inertia without changing the grip or motion goal."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

from .ms_aperture import load_mesh
from .ms_cargo import GOAL, GROUPS, MASS, OUT, equipment, fly, path_for, proxies, setup
from .state_study import write_rows


def test_case(args):
    archive, key, label, output = args
    reg, items = equipment(archive, key)
    mesh = load_mesh(archive, key)
    item = items[label]
    with TemporaryDirectory() as tmp:
        base, model = setup(key, Path(tmp), proxies(item))
    nominal = path_for(base, model, GOAL)
    rows = []
    for scale in (0.8, 1.2):
        kg = scale * MASS
        folder = output / key / label / str(round(kg))
        folder.mkdir(exist_ok=True, parents=True)
        p, r = setup(key, folder, proxies(item, kg))
        info = fly(p, r, mesh, reg, item, nominal, folder)
        best = info["loaded"]
        stale = info["reuse"]
        rows.append(
            dict(
                machine=key,
                item=label,
                model_kg=MASS,
                mass_kg=kg,
                work_kJ=best["work_kJ"],
                stale_work_kJ=stale["work_kJ"],
                stale_deg=stale["peak_angle_deg"],
                stale_half_deg=info["reuse_half"]["peak_angle_deg"],
                corrected_deg=best["peak_angle_deg"],
                corrected_half_deg=info["loaded_half"]["peak_angle_deg"],
                rematched=best["valid"] and info["loaded_half"]["valid"],
                stale=stale["valid"] and info["reuse_half"]["valid"],
                min_gap_m=min(r["surface"]["min_gap_m"] for r in info.values()),
            )
        )
    print(key, label, [round(r["stale_deg"], 3) for r in rows], flush=True)
    return rows


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("archive", type=Path)
    cli.add_argument("--output", type=Path, default=OUT / "mass")
    cli.add_argument("--workers", type=int, default=4)
    a = cli.parse_args()
    tasks = [(a.archive, k, label, a.output) for k in GROUPS for label in GROUPS[k] if label != "chain"]
    with ProcessPoolExecutor(a.workers) as pool:
        rows = [row for run in pool.map(test_case, tasks) for row in run]
    write_rows("summary", rows, a.output)


if __name__ == "__main__":
    main()
