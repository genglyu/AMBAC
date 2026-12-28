"""Common symmetric stances under the vector nozzle limits.

One posture is selected for all layouts by increasing the weakest steady
acceleration, with every nozzle free of geometric obstructions at neutral.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from . import OUT
from .authority import expand, generate, hardware, limits
from .build import write
from .clearance import audit
from .common import D2R
from .envelope import Envelope
from .strategy import RIGS, SEED

FOLDER = OUT / "mobility"


def score(q):
    values = []
    try:
        for key, variant in RIGS:
            rig = hardware(key, variant)
            if not audit(key, q, rig.usable)["passed"]:
                return None
            e = Envelope(rig, q)
            if (e.half < 0).any():
                return None
            m = e.radius(tolerance=0.001)["radius_kN"] * 1.0e3 / rig.mass
            values.append(m)
    except ArithmeticError:
        return None
    return min(values), values, q


def search(workers=10, power=9):
    FOLDER.mkdir(parents=True, exist_ok=True)
    original = np.array(json.loads((OUT / "authority.json").read_text())["search"]["pose_deg"]) * D2R
    gen = np.random.default_rng(SEED + 37)
    bounds = D2R * limits()
    count = 0
    clear = 0
    with ProcessPoolExecutor(workers) as pool:

        def evaluate(q):
            nonlocal count, clear
            items = list(pool.map(score, q, chunksize=2))
            count += len(items)
            clear += sum(x is not None for x in items)
            return items

        trials = evaluate(np.vstack([original, generate(power)]))
        nominal = trials[0][:2]
        local = sorted([x for x in trials if x is not None], key=lambda item: -item[0])[:4]
        hist = [local[0][0]]
        print(count, hist[-1], flush=True)
        for span in [0.15, 0.10, 0.08, 0.06, 0.05, 0.04, 0.03, 0.02, 0.012, 0.008, 0.005, 0.002]:
            perturbations = []
            for _, _, q in local:
                center = q[[0, 1, 2, 3, 8, 9, 10, 11, 12, 13]]
                step = np.vstack([np.eye(10), -np.eye(10), gen.uniform(-1, 1, (10, 10))])
                perturbations.extend(
                    expand(np.clip(center + span * step * np.ptp(bounds, axis=1), *bounds.T))
                )
            results = evaluate(perturbations)
            for i, row in enumerate(local):
                options = [x for x in results[30 * i : 30 * i + 30] if x is not None]
                local[i] = max([row, *options], key=lambda item: item[0])
            hist.append(max(x[0] for x in local))
            print(count, hist[-1], flush=True)
    val, j, q = max(local, key=lambda item: item[0])
    info = dict(
        power=power,
        candidates=count,
        evaluated=clear,
        trace_m_s2=hist,
        original_m_s2=nominal[1],
        minimum_m_s2=val,
        per_layout_m_s2=j,
        pose_deg=(q / D2R).tolist(),
        seed=SEED + 37,
    )
    print(info, flush=True)
    write(FOLDER / "stance.json", info)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--power", type=int, default=9)
    a = ap.parse_args()
    search(a.workers, a.power)
