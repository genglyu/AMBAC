"""Zero-motion joint command, the same 130 directions, 18 seconds and fixed nozzles.

The static set of open apertures and the hardware budgets are those from the
original comparison. This measures coverage at one clock only.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.authority import DIRECTIONS
from ambac.twin.build import write
from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from ambac.twin.ms_comparison import ASSETS, DEADLINE, execute, load_case
from scripts.conference.powered import impulse


def test_direction(task):
    folder, key, index = task
    target = Rotation.from_rotvec(DIRECTIONS[index] * np.pi / 6)
    t0 = perf_counter()
    result = dict(
        vehicle=key,
        axis=index,
        direction=DIRECTIONS[index].tolist(),
        time_s=DEADLINE,
        passed=False,
        readings=[],
        rejections=[],
    )
    name = folder / f"{key}-{index:02d}"
    try:
        job = load_case(ASSETS, key, 0.0, target=target)
    except (ArithmeticError, ValueError) as exc:
        result["rejections"].append(dict(stage="path", reason=str(exc)))
    else:
        req, _, c = job
        if (req.target.inv() * target).magnitude() > 1.0e-10 or c.passive:
            raise ValueError("Different actuator set or target")
        result["apertures"] = int(sum(c.rig.usable))
        for res in (12, 24):
            try:
                r = execute((job, ASSETS), key, 0.0, DEADLINE, "flow", res, folder)
            except (ValueError, ArithmeticError, AssertionError) as exc:
                if isinstance(exc, AssertionError) and str(exc) != "Hardware limit":
                    raise
                result["rejections"].append(dict(stage=res, reason=str(exc)))
                continue
            if r["hold_s"] < 2 - 1e-8 or r["fuel_kg"] <= 0 or r["delta_joint_deg"] >= 1e-6:
                raise ArithmeticError("Unverified coast, actuator or supply")
            # The original internal id does not include the direction.
            result["readings"].append(impulse(r) | dict(id=f"{key}_axis{index:02d}_t1800"))
        if not result["rejections"]:
            a, b = result["readings"]
            if not all(
                np.isclose(a[k], b[k], rtol=1e-3, atol=1e-5) for k in ("scalar_Ns", "load", "work_kJ")
            ):
                raise ArithmeticError("Resolution sensitivity")
            result["passed"] = True
    result["wall_s"] = perf_counter() - t0
    write(name.with_suffix(".json"), result)
    print(key, index, "pass" if result["passed"] else result["rejections"], flush=True)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--workers", type=int, default=1)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    tasks = [(a.output, k, i) for i in range(len(DIRECTIONS)) for k in ORDER]
    with ProcessPoolExecutor(a.workers) as pool:
        results = list(pool.map(test_direction, tasks))
    totals = {}
    for key in ORDER:
        selected = [r for r in results if r["vehicle"] == key]
        if len({r["apertures"] for r in selected if "apertures" in r}) != 1:
            raise ValueError("Changed static apertures")
        totals[key] = sum(r["passed"] for r in selected)
    write(
        a.output / "jet_sphere.json",
        dict(
            method=file_digest(Path(__file__)),
            comparison=file_digest(Path(__file__).resolve().parents[2] / "ambac/twin/ms_comparison.py"),
            angle_deg=30,
            time_s=DEADLINE,
            summary=totals,
            results=results,
        ),
    )
    print(totals)


if __name__ == "__main__":
    main()
