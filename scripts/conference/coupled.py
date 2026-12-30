"""Paired, clocked actuation study using the registered five-body fleet.

One report per task. A missing actuator family is an unsuccessful search,
never a zero-length or infinite-duration measurement.
"""

import argparse
from pathlib import Path
from time import perf_counter

import casadi
import mujoco
import numpy as np
import scipy

from ambac.twin.control.coupled import search
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.design_data import DATA, ORDER
from scripts.conference.media import ROOT, pack, read

FAMILY = "ambac.coupled/1"
SETS = ("primary", "wide", "free", "rated", "half", "extra")


def context():
    base = ROOT / "ambac/twin"
    files = [Path(__file__), *(base / "control/coupled").glob("*.py")]
    files += [
        base / (k + ".py")
        for k in (
            "ms_comparison",
            "ms_aperture",
            "ms_authority",
            "flight",
            "effort",
            "ms_trim",
            "design_data",
        )
    ]
    return dict(
        schema=FAMILY,
        versions=dict(
            casadi=casadi.__version__,
            mujoco=mujoco.__version__,
            numpy=np.__version__,
            scipy=scipy.__version__,
        ),
        inputs={str(p.relative_to(ROOT)): file_digest(p) for p in sorted(files)},
    )


def settings(key, mode, study):
    if mode not in search.MODES or key not in ORDER or study not in SETS:
        raise ValueError("Unregistered trial")
    n = 15 if key == "ball" else 10
    if study == "extra":
        n = {"rx78": 11, "zaku": 12, "ball": 18, "zeong": 15, "oggo": 15}[key]
    scale = {"rated": 1.0, "half": 0.5}.get(study)
    return dict(
        key=key,
        mode=mode,
        blocks=n,
        power_kw=scale * DATA[key]["generator_kW"] if scale else None,
        wide=study in ("wide", "free"),
        relaxed=study == "free",
    )


def run_case(root, key, mode, study, indices):
    ctx = context()
    options = settings(key, mode, study)
    header = dict(method=digest(ctx), study=study, settings=options)
    folder = root / study
    folder.mkdir(exist_ok=True, parents=True)
    solver = None
    for i in indices:
        if not 0 <= i < 26:
            raise ValueError("Axis outside fixed design")
        target = search.DIRECTIONS[i]
        row = dict(**header, axis=i, rotvec_deg=(target * 30).tolist())
        code = f"{key}-{i:02}-{mode}"
        p = folder / (code + ".json")
        if p.exists():
            old = read(p)
            if any(old[k] != v for k, v in row.items()):
                raise ValueError("Stale result " + code)
            continue
        if solver is None:
            solver = search.Search(**options)
        tic = perf_counter()
        record, z = solver.run(i)
        row.update(**record, host_s=perf_counter() - tic)
        if z is not None:
            idx = slice(None, None, 24)
            np.savez_compressed(
                folder / (code + ".npz"),
                **{
                    name: z[name][idx]
                    for name in ("t", "qpos", "qvel", "u", "tau", "integrals", "H", "com", "axes")
                },
            )
        temp = p.with_suffix(".partial")
        pack(temp, row)
        temp.replace(p)
        status = (
            row["readings"][1]["time_s"]
            if row["passed"]
            else row["attempts"][-1].get("reason", "budget")
        )
        print(study, code, status, len(row["attempts"]), round(row["host_s"], 2), flush=True)


def main():
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("folder", type=Path)
    arg.add_argument("study", choices=SETS)
    arg.add_argument("vehicle", choices=ORDER)
    arg.add_argument("mode", choices=search.MODES)
    arg.add_argument("axes", nargs="*", type=int, choices=range(26))
    args = arg.parse_args()
    run_case(
        args.folder,
        args.vehicle,
        args.mode,
        args.study,
        args.axes or [8] + [i for i in range(26) if i != 8],
    )


if __name__ == "__main__":
    main()
