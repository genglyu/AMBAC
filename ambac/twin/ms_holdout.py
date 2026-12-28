"""Independent, not re-sampled parameter stress test on 100 new packets.

Use the next 20 legacy streams per craft (no geometry-based redraw for the
new model), then derate every surviving jet independently to 70..100%.
One quarter lose a main valve, one half a preselected attitude valve.
The thresholds, horizon, controller and score stay fixed across the five.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .build import write
from .condition import assemble
from .design_data import ORDER
from .ms_model import FOLDER
from .state_study import EVENT, random_probe, trial, write_rows

OUT = FOLDER / "holdout"
SEED = 20261228


def packet(k, i):
    t = random_probe(k, i)
    t.name = t.name.replace("_probe_", "_fresh_")
    state = t.job["state"]
    state["vehicle"] = k + "_ms"
    c = assemble(state["vehicle"], limbs=state["limbs"])
    rng = np.random.default_rng(np.random.SeedSequence([SEED, ORDER.index(k), i]))
    state["ports"] = {j.name: float(rng.uniform(0.7, 1.0)) for j in c.plant.ports if j.limit > 0}
    if i % 4 == 2:
        mains = [p.name for p in c.plant.ports if p.group == "main"]
        t.events = {EVENT: [str(rng.choice(mains))]}
    t.job["options"] = dict(supply="native", self_contact="allow", allocation="bounded")
    return t


def run_one(args, *, root=OUT):
    k, i = args
    t = packet(k, i)
    try:
        row = trial(t, root=root)
    except (ArithmeticError, ValueError) as e:
        row = dict(
            id=t.name,
            group=t.group,
            key=t.job["state"]["vehicle"],
            case=t.fault,
            passed=False,
            reason="input: " + str(e),
        )
    row.update(family=k, stream=i, valve_group="rcs" if i % 2 else "main" if i % 4 == 2 else "none")
    write(root / t.name / "status.json", row)
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=6)
    from functools import partial

    p.add_argument("--validation", action="store_true", help="Independent streams 40..59")
    a = p.parse_args()
    start = 40 if a.validation else 20
    root = OUT.parent / "validation" if a.validation else OUT
    jobs = [(k, i) for i in range(start, start + 20) for k in ORDER]
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(partial(run_one, root=root), jobs))
    write_rows("summary", rows, root)
    for k in ORDER:
        print(k, sum(r["passed"] for r in rows if r["family"] == k), "/20")


if __name__ == "__main__":
    main()
