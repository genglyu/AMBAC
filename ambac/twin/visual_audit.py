"""Optional checks of the retargeted surface. Never consumed by dynamics."""

import argparse
import json

import numpy as np

from . import OUT, VEHICLES
from .build import write
from .clearance import VisualCheck
from .study import FLIGHTS


def inspect(key, full=True, n=101):
    checker = VisualCheck(key, full=full)
    result = dict(model="full" if full else "preview", samples=n, flights={})
    for prefix in ["rx78"] if key == "rx78" else ["zaku", "kit"]:
        for file in sorted(FLIGHTS.glob(prefix + "_*.npz")):
            with np.load(file) as d:
                ids = np.unique(np.linspace(0, len(d["u"]) - 1, n, dtype=int))
                q = d["qpos"][ids, 7:]
                u = d["u"][ids]
                move = d["gimbal"][ids] if "gimbal" in d else None
                if move is not None:
                    desc = json.loads(file.with_suffix(".json").read_text())["gimbal"]
            pairs, hits = {}, {}
            for i, (pose, cmd) in enumerate(zip(q, u, strict=True)):
                steering = None
                if move is not None:
                    steering = {
                        j: (a, b)
                        for j, a, b in zip(desc["ids"], desc["nominal_axes"], move[i], strict=True)
                    }
                touching, plumes = checker.at(pose, np.flatnonzero(cmd > 0), steering=steering)
                for a, b in touching:
                    pairs.setdefault(a + "/" + b, int(ids[i]))
                for name, keys in plumes.items():
                    for k in keys:
                        hits.setdefault(name + "/" + k, int(ids[i]))
            result["flights"][file.stem] = dict(body=pairs, plume=hits)
            print(file.stem, pairs, hits, flush=True)
    write(OUT / key / "surface_check.json", result)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--preview", action="store_true")
    a = p.parse_args()
    for k in VEHICLES:
        inspect(k, not a.preview)
