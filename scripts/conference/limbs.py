"""Practice a family of periodic shape proposals on nominal one-arm mechanisms.

Only an observed joint signature may retrieve a proposal. There is no access
to estimated or private loads, sensor seeds, or evaluations of this policy.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from dataclasses import replace
from functools import lru_cache
from pathlib import Path
from time import perf_counter
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.spatial import Connection
from ambac.twin.authority import DIRECTIONS
from ambac.twin.build import write
from ambac.twin.contact import enable
from ambac.twin.control.adaptive.body import Sample, calibrated
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.model import NoSolution
from ambac.twin.control.spline import SETTINGS, Field, Search
from ambac.twin.control.spline_clock import clamped, retime
from ambac.twin.fleet import catalogue_digest
from scripts.conference.media import ROOT, read

VEHICLES = ("oggo", "zeong", "ball")
PARTS = ("left_arm", "right_arm")
# (size of the cyclic block, number of copies, number of end coefficients, seed)
STARTS = {
    "oggo": [(12, 5, 4, 4), (12, 7, 4, 1), (14, 10, 4, 4), (14, 16, 5, 1)],
    "zeong": [(12, 10, 4, 1), (12, 14, 4, 1), (16, 16, 4, 4), (12, 21, 4, 1)],
    "ball": [(10, 2, 4, 1), (10, 3, 4, 4), (14, 4, 4, 1), (12, 7, 4, 2)],
}


def inverse(name, detached):
    b = calibrated(name, (detached,))
    model = enable(deepcopy(b.craft)).plant.model
    q = b.craft.q
    mass = b.dynamics(Sample.read(b.d))[0]
    reduced = mass[6:, 6:] - mass[6:, :6] @ np.linalg.solve(mass[:6, :6], mass[:6, 6:])
    rig = SimpleNamespace(
        m=model, key=name, speed=b.speed, effort=b.effort, range=np.array([b.low, b.high])
    )
    return SimpleNamespace(
        rig=rig, q0=q, conn=Connection(b.m), H=reduced, axes=list(b.names), conn_name=name
    )


@lru_cache(maxsize=4)
def arm_field(name, detached):
    return Field.build(inverse(name, detached))


class Strokes(Search):
    """A long spline steered by a small number of distinct joint vectors.

    Repeated coefficients share a derivative. The first and last strokes
    have separate variables, with velocity and acceleration clamped at rest.
    """

    def __init__(self, inv, goal, start, field):
        cycle, copies, ends, seed = start
        recipe = replace(SETTINGS[inv.conn_name], knots=cycle + 2 * ends, seed=seed)
        self.full = cycle * copies + 2 * ends
        indices = [
            *range(ends),
            *list(range(ends, ends + cycle)) * copies,
            *range(ends + cycle, 2 * ends + cycle),
        ]
        self.weights = np.eye(recipe.knots)[indices]
        self.basis_fn = clamped(self.weights)
        self.cache = {}
        super().__init__(inv, goal, recipe, field if inv.rig.key == "zeong" else None)
        self.field = field
        self.long = True
        steps = self.full * 4
        b = self.table(steps)
        self.base = b
        self.Q = (b[1].T @ b[1] + 0.00035 / copies**2 * (b[2].T @ b[2])) / steps / copies**2

    def basis(self, steps):
        ratio = steps // self.opts.knots
        samples = {100: 32, 8: 6, 18: 9}
        return self.table(samples[ratio] * self.full if ratio in samples else steps)

    def table(self, steps):
        if steps not in self.cache:
            x = np.linspace(0, 1, steps + 1)
            self.cache[steps] = np.stack([self.basis_fn(x, i) for i in range(3)])
        return self.cache[steps]

    def plan(self):
        x = self.long_path(np.random.default_rng(self.opts.seed))
        k = self.weights @ x
        b = clamped(k)

        def shape(s):
            return self.inv.q0 + b(s), b(s, 1), b(s, 2)

        path = SimpleNamespace(
            controls=k, key=self.key, course=None, gates=np.linspace(0, 1, 5), shape=shape
        )
        timed = retime(self.inv, path, count=min(self.full, 128)).path
        return x, timed


def train(task):
    folder, name, detached, axis, context = task
    tag = f"{name}-{detached}-{axis:02d}"
    file = folder / (tag + ".json")
    if file.exists():
        result = read(file)
        if result["context"] != context or result["id"] != tag:
            raise ValueError("Stale practice results")
        return result
    inv = inverse(name, detached)
    goal = Rotation.from_rotvec(DIRECTIONS[axis] * np.pi / 6)
    field = None if inv.rig.key == "oggo" else arm_field(name, detached)
    attempts = []
    answer = None
    recipes = STARTS[inv.rig.key]
    caps = (True, False) if inv.rig.key == "zeong" else (False,)
    for limited, start in ((flag, params) for flag in caps for params in recipes):
        t0 = perf_counter()
        model = Strokes(inv, goal, start, field)
        if limited:
            # Leave authority for trimming on a three-axis arm. Only the
            # final coefficient is restricted. The measured path may differ.
            for i, q in enumerate((90.0, 19.0, 45.0)):
                lo, hi = model.bounds[-3 + i]
                model.bounds[-3 + i] = lo, min(hi, np.deg2rad(q) - inv.q0[i])
        entry = dict(settings=start, limited_end=limited)
        try:
            x, path = model.plan()
            entry["duration_s"] = path.duration
            if path.duration < 81:
                answer = dict(
                    vehicle=name,
                    missing=detached,
                    direction=axis,
                    joints=inv.axes,
                    layout=start[:3],
                    offsets_rad=x.tolist(),
                    clock_coefficients=path.c.tolist(),
                )
        except (ArithmeticError, NoSolution, np.linalg.LinAlgError) as exc:
            entry["rejected"] = str(exc)
        entry.update(wall_s=perf_counter() - t0, trace=model.history)
        attempts.append(entry)
        if answer is not None:
            break
    print(tag, len(attempts), round(attempts[-1].get("duration_s", 0), 2), bool(answer), flush=True)
    result = dict(id=tag, context=context, attempts=attempts, proposal=answer)
    write(file, result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    folder = args.folder
    folder.mkdir(parents=True, exist_ok=True)
    sources = [
        Path(__file__),
        *(
            ROOT / "ambac/twin/control" / f
            for f in ("spline.py", "spline_clock.py", "spline_clearance.py", "adaptive/body.py")
        ),
    ]
    context = dict(
        catalogue_sha256=catalogue_digest(),
        engine=mj.__version__,
        numpy=np.__version__,
        code={f.name: file_digest(f) for f in sources},
        starts=STARTS,
        axes=DIRECTIONS.tolist(),
    )
    tasks = [
        (folder, name, part, int(i), digest(context))
        for name in VEHICLES
        for part in PARTS
        for i in [8, *np.delete(np.arange(26), 8)]
    ]
    with ProcessPoolExecutor(args.workers) as pool:
        results = list(pool.map(train, tasks))
    selected = [r.pop("proposal") for r in results]
    rows = [r for r in selected if r is not None]
    write(folder / "practice.json", dict(**context, results=results))
    write(
        folder / "strokes.json",
        dict(catalogue_sha256=catalogue_digest(), context=digest(context), strokes=rows),
    )
    print(len(rows), "proposals from", len(tasks), "tasks")


if __name__ == "__main__":
    main()
