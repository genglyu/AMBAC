"""The economy objective is separate from the earlier free-end, minimum-time search."""

import numpy as np

from ..coupled.guards import Walls, plumes
from .optimize import setup
from .plant import GENEROUS, TICKS
from .shoot import preflight, shoot, strip
from .verify import verify


def candidate(a, locked, *, warm=None, log=print, attempts=6, enforce=False, initial=1.0):
    N = len(TICKS)
    limits = np.ones((len(a.ids), N))
    walls = Walls(a.original, N)
    generous = a.fraction == GENEROUS
    if not 0 < initial <= 1 or attempts < 1:
        raise ValueError("Invalid search radius or budget")
    solve = setup(a, locked=locked, zero=generous, enforce=enforce)
    attempts_log = []
    amplitude = initial
    seed = warm
    for trial in range(attempts):
        row = dict(amplitude=amplitude)
        attempts_log.append(row)
        try:
            p, iters = solve(
                a.request.target, warm=seed, limits=limits, walls=walls, amplitude=amplitude
            )
            row["iterations"] = iters
            seed = p
            row["predicted_Ns"] = float(p.force.sum(0) @ p.dt)
            h, prog, errors = shoot(a, p, locked, limits)
            row["correction"] = errors
            preflight(a, h, locked)
            core = strip(h)
            if not locked and walls.find(core, n=40, buffer=0.025):
                row["discard"] = "Collision cut"
                if trial >= 2:
                    amplitude *= 0.85
                    if initial < 1.0 and trial % 2 == 0:
                        walls = Walls(a.original, N)
                        seed = warm
                log(row)
                continue
            if h.force.any() and plumes(a.name, a.request, a.original, core, a.ids, limits, n=32):
                row["discard"] = "Nozzle mask"
                log(row)
                continue
            tested, z = verify(a, prog, locked)
            log(dict(passed=True, attempt=trial + 1, impulse=tested[-1]["scalar_Ns"]))
            return dict(attempts=attempts_log, commands=prog.export(), readings=tested), h
        except (ArithmeticError, AssertionError) as exc:
            row["discard"] = str(exc)
            log(row)
            if locked:
                break
            # Keep the same budget and safety margins. Shrink the limb search box.
            amplitude *= 0.75
            walls = Walls(a.original, N)
            seed = warm
    return dict(attempts=attempts_log, commands=None, readings=None), None
