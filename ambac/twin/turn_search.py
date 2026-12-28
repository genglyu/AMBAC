"""Select and retime feasible zero-jet strokes, with optional free endpoint.

This optimizer may spend longer than the learned small-angle inverse. It keeps
the original turn as a candidate, projects each new shape onto its SO(3)
target, and scores only paths with sufficient joint and geometry margins.
"""

import copy
from dataclasses import dataclass
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from .common import D2R
from .cycle import loads, retime, shape_search
from .slew import Stroke


@dataclass
class Candidate:
    name: str
    loop: Stroke | None
    count: int
    finish: Stroke | None
    seconds: float
    work: float
    score: float

    def report(self):
        return dict(name=self.name, cycles=self.count, T_s=self.seconds, work_kJ=self.work, J=self.score)


def uniform_work(inv, stroke):
    """Integrate max(tau_j dq_j, 0) in path coordinates at constant phase rate."""
    _, _, w = loads(inv, stroke.keys, 480, 4)
    return float(np.maximum(0, w.sum(axis=1)).sum() / stroke.T**2)


def choose(inv, rv, loop, count, finish, loss):
    start = perf_counter()
    penalty = loss.work / (10.0 * loss.time)  # J * 30 / w_t = T + penalty * W[kJ]
    options = []
    attempts = []

    def add(name, first, n, last):
        a, wa = first or (None, 0.0)
        b, wb = last or (None, 0.0)
        t = (a.T * n if a else 0.0) + (b.T if b else 0.0)
        w = wa * n + wb
        options.append(Candidate(name, a, n, b, t, w, float(loss.total(t, 0.0, w))))

    def profile(stroke):
        if stroke is None:
            return None
        initial = uniform_work(inv, stroke)
        if stroke.T >= 0.16:
            try:
                timed, T, W = retime(inv, stroke, penalty=penalty)
                if T + penalty * W < stroke.T + penalty * initial:
                    s = copy.copy(stroke)
                    s.clock, s.T = timed.phase, T
                    s.phase_coefficients = timed.c
                    return s, W
            except (ArithmeticError, ValueError):
                pass
        return stroke, initial

    def shape(vec, *, release):
        goal = Rotation.from_rotvec(vec)
        record = dict(deg=(vec / D2R).tolist(), release=release)
        attempts.append(record)
        try:
            keys = shape_search(inv, goal, regularization=0.02, release=release)
            result = profile(Stroke(inv.rig, inv.conn, keys, goal))
            record["feasible"] = True
            return result
        except (ArithmeticError, ValueError) as error:
            record.update(feasible=False, reason=str(error))
            return None

    def loops(vec, last):
        # Rotation per cycle is anisotropic. These are search seeds, not limits.
        base = np.linalg.norm(vec / D2R / [8.0, 10.0, 22.5])
        for n in sorted({max(1, int(np.ceil(base * x - 1.0e-8))) for x in (1.0, 1.5)}):
            first = shape(vec / n, release=False)
            if first:
                add("hybrid" if last else "closed", first, n, last)

    if loop is None and finish is None:
        return None, 0, None, dict(selected="rest", options=[], attempts=[])
    base_loop = (loop, uniform_work(inv, loop)) if loop else None
    base_end = (finish, uniform_work(inv, finish)) if finish else None
    add("uniform", base_loop, count, base_end)
    final = profile(finish)
    add("retimed", profile(loop), count, final)
    if count:
        if finish is None:
            loops(rv, None)
        else:
            # Aim for a single non-repeating stroke first. An untrained task
            # never goes through the learned inverse without a domain check.
            direct = None
            if np.linalg.norm(rv / D2R / [40.0, 65.0, 95.0]) <= 1.15:
                direct = shape(rv, release=True)
            if direct:
                add("single", None, 0, direct)
            else:
                # Keep the last rotation collinear with the cycles, so their
                # ordered product is exactly the requested relative rotation.
                scale = np.linalg.norm(rv / D2R / [22.0, 42.0, 58.0])
                extra = shape(rv / scale, release=True) if scale > 1.01 else None
                if extra:
                    loops(rv - extra[0].goal.as_rotvec(), extra)
                loops(rv - finish.goal.as_rotvec(), final)

    selected = min(options, key=lambda x: x.score)
    data = dict(
        selected=selected.name,
        penalty_s_per_kJ=penalty,
        options=[x.report() for x in options],
        attempts=attempts,
        search_ms=(perf_counter() - start) * 1e3,
    )
    for label, s in (("loop", selected.loop), ("finish", selected.finish)):
        if s is not None:
            data[label] = dict(
                keys=s.keys.tolist(),
                seconds=s.T,
                clock=getattr(s, "phase_coefficients", np.array([])).tolist(),
            )
    return selected.loop, selected.count, selected.finish, data
