"""Re-integrate the very same command of two single-arm cargo trials.

The short comparison does not resample feedback. It starts separately from
each saved launch position and velocity and holds the original command. Compare
the signs of MuJoCo distance and SAT even though their positive values differ.
"""

import argparse
from pathlib import Path

from scripts.conference.interval import replay
from scripts.conference.media import OUT, pack, read

WITNESSES = (
    ("cargo", 27, ("anticipate", "interior")),
    ("loaded", 122, ("neighbours", "checked")),
)
NAMES = ["collision_hull_12", "collision_fore_r_1"]
START = 85.16


def extract(original, sampling):
    rows = []
    for batch, case, modes in WITNESSES:
        for j, mode in enumerate(modes):
            src = original if mode == "anticipate" else sampling
            for dt in (5000, 2500):
                folder = src / batch / f"{case:03d}-{dt}-{mode}"
                task = read(folder / "readings.json")
                if (
                    task["vehicle"] != "zeong"
                    or task["outcome"] != ("success" if j else "failure")
                    or task["mode"] != mode
                    or task["case"] != case
                    or task["step_us"] != dt
                ):
                    raise ValueError("Unrecognized cargo case")
                for us in (dt, 125, 25):
                    row = replay(folder, NAMES, us * 1e-6, START, 0.04)
                    if (
                        bool(row["first_last_s"]) == bool(j)
                        or min(row["sat_mm"][:: len(row["sat_mm"]) - 1]) <= 0
                    ):
                        raise ValueError("Changed intersection status")
                    print(batch, mode, dt, us, row["first_last_s"], round(min(row["engine_mm"]), 5))
                    rows.append(
                        row
                        | dict(
                            batch=batch,
                            case=case,
                            mode=mode,
                            coarse_us=dt,
                            refined_us=us,
                            survey=task["survey"],
                            commands=task["rebuilt"],
                        )
                    )
    return dict(names=NAMES, start_s=START, interval_s=0.04, results=rows)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("original", type=Path)
    p.add_argument("sampling", type=Path)
    p.add_argument("--output", type=Path, default=OUT / "data/windows.json")
    a = p.parse_args()
    pack(a.output, extract(a.original, a.sampling))


if __name__ == "__main__":
    main()
