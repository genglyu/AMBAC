"""Matched comparison using the original 12 axes and a straight initial pose."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from time import perf_counter

from .constrained import CargoMission
from .experiment import RESULTS, save_csv
from .mission import Options, Weights
from .origin import Layout, static, vehicle
from .spatial import model
from .spatial_export import orientation
from .verify_spatial import motion_bound

DEST = RESULTS / "origin"
MIXED = (17, -21, 33)
LAYOUTS = dict(
    h12=None,
    early=Layout(),
    middle=Layout(stage="middle"),
    back=Layout(carry="back"),
    core=Layout(carry="core"),
    bare=Layout.bare(),
)


def jobs():
    for name in LAYOUTS:
        for test in ("reset", "free", "lock"):
            yield (name, test)
    for name in ("early", "middle", "h12"):
        for test in ("jets", "hybrid", "equal", "wrists"):
            if test == "wrists" and name == "h12":
                continue
            yield (name, test)


def comparison(job):
    from dataclasses import replace

    name, test = job
    layout = LAYOUTS[name]
    if test == "wrists":
        layout = replace(layout, pods="wrist-ankle")
    m = model() if layout is None else vehicle(layout)
    modes = dict(jets="jets", wrists="jets", hybrid="hybrid", equal="auto")
    opts = Options(
        Weights() if test == "equal" else Weights(0, 0, 1),
        modes.get(test, "ambac"),
        refine=60,
        lock_bends=test == "lock",
        reset=test != "free",
        multistart=True,
    )
    mission = CargoMission(orientation(MIXED), options=opts, vehicle=m)
    t = perf_counter()
    run = mission.run(name + "_" + test, steps=2000)
    p = run.plan
    s = run.stats
    s.update(layout=name, test=test, speed_bound=motion_bound(m, p.keys))
    print(
        s["name"],
        round(s["duration_s"], 4),
        s["mode"],
        s["closed"],
        s["cycles"],
        "elapsed",
        round(perf_counter() - t, 2),
        flush=True,
    )
    return dict(
        plan=asdict(p),
        options=asdict(opts),
        stats=s,
        static=static(m),
        layout=None if layout is None else asdict(layout),
        proposals=len(mission.candidates),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=10)
    args = parser.parse_args()
    DEST.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        records = list(pool.map(comparison, jobs()))
    (DEST / "controls.json").write_text(
        json.dumps(records, indent=2, allow_nan=False, default=lambda v: v.item()) + "\n"
    )
    save_csv(DEST / "controls.csv", [r["stats"] for r in records])


if __name__ == "__main__":
    main()
