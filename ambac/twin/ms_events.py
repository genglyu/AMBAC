"""Measure loss, latch and impulse responses mid-stroke on new mechanisms."""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from . import impact_study
from .condition import assemble
from .controller import record_state
from .ms_ambac import OUT as SHAPES
from .ms_model import FOLDER
from .state_study import write_rows

OUT = FOLDER / "events"


def snapshot(key):
    c = assemble(key + "_ms", physical=True)
    with np.load(SHAPES / "guarded" / f"{key}_30_08_resolved.npz") as z:
        # Choose the nearest *moving* sample to the 45% mark. A mark
        # exactly on a loop boundary would test a stationary latch.
        time = z["t"]
        speed = np.linalg.norm(z["qvel"][:, 6:], axis=1)
        candidates = np.flatnonzero(speed >= 0.3 * speed.max())
        index = int(candidates[np.argmin(abs(time[candidates] - 0.45 * (time[-1] - 2.0)))])
        return float(z["t"][index]), record_state(c, z, index)


def run_one(spec):
    name, mode = spec
    return impact_study.evaluate(
        (name + "_ms", mode), root=OUT, snapshot=snapshot(name), supply="native"
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=5)
    a = p.parse_args()
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(run_one, impact_study.CASES))
    write_rows("summary", rows, OUT)


if __name__ == "__main__":
    main()
