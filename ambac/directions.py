"""Equal-angle reorientation across a grid of axes on the unit sphere."""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.spatial.transform import Rotation

from .coverage import _flight
from .experiment import RESULTS, save_csv
from .mission import Options, Weights
from .spatial import IDENTITY, quaternion

OUT = RESULTS / "directions"
MODES = ("ambac", "hybrid", "jets")


def axes():
    """Azimuth is measured from +X to +Y. Elevation is positive towards +Z."""
    for latitude in range(-90, 91, 15):
        for longitude in [0] if abs(latitude) == 90 else range(-180, 180, 15):
            el, az = np.deg2rad([latitude, longitude])
            axis = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
            axis[np.abs(axis) < 1e-12] = 0
            yield longitude, latitude, axis


def sweep(jobs=10, steps=1600, refine=0):
    info = []
    tasks = []
    for i, (az, el, axis) in enumerate(axes()):
        goal = quaternion(Rotation.from_rotvec(axis * np.pi / 2))
        for mode in MODES:
            info.append(dict(az_deg=az, el_deg=el, axis_x=axis[0], axis_y=axis[1], axis_z=axis[2]))
            opt = Options(Weights(0, 0, 1), mode, refine=refine)
            tasks.append((i, "quarter", IDENTITY, goal, mode, steps, opt))
    rows = []
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        for meta, r in zip(info, pool.map(_flight, tasks), strict=True):
            rows.append(dict(**meta, **r))
            if not r["valid"]:
                print("FAIL", r, flush=True)
            if len(rows) % 48 == 0:
                print(f"{len(rows)}/{len(tasks)}", flush=True)
    OUT.mkdir(exist_ok=True, parents=True)
    fields = dict.fromkeys(k for r in rows for k in r)
    name = "quarter_turn.csv" if not refine else f"refine_{refine}.csv"
    save_csv(OUT / name, [{k: r.get(k, "") for k in fields} for r in rows])
    if not all(r["valid"] for r in rows):
        raise AssertionError("Some axis trials did not converge")
    for mode in MODES:
        group = [r for r in rows if r["mode"] == mode]
        print(
            mode,
            len(group),
            np.percentile([r["duration_s"] for r in group], [0, 50, 100]),
            "s",
            "max hold error",
            max(r["hold_error_deg"] for r in group),
            flush=True,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=10)
    parser.add_argument("--steps", type=int, default=1600)
    parser.add_argument("--refine", type=int, default=0)
    sweep(**vars(parser.parse_args()))
