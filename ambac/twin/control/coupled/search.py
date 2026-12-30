"""Offline minimum-time proposal search with three actuator settings."""

from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from ...authority import DIRECTIONS
from ...common import G0
from ...flight import PERIOD
from ...ms_comparison import ASSETS, load_case, scenario
from .command import Program, verify
from .correct import close
from .guards import Walls, plumes
from .transcribe import layout

MODES = ("limbs", "both", "jets")


def box(key, r, N, *, wide=False, local=False):
    """Optional local neighborhoods of the starting pose. Never widen hard stops."""
    lo, hi = np.rad2deg(r.range)
    if key in ("rx78", "zaku") and not wide:
        lo[[1, 5]] = 16
        lo[[9, 15]] = 2
        if local:
            bound = 11 if key == "zaku" else 28
            lo[[2, 6]] = -bound
            hi[[2, 6]] = bound
    elif key == "zeong" and not wide:
        lo = np.array([4, 18, 35] * 2)
        hi = np.array([57, 24, 57] * 2)
    elif key == "oggo" and not wide:
        lo = np.array([-8.5, -8, -25] * 2)
        hi = np.array([8.5, 55, 78] * 2)
    elif key == "ball" and not wide:
        lo[[1, 4]] = 0
    return tuple(np.repeat(np.deg2rad(v)[:, None], N, axis=1) for v in (lo, hi))


def partition(seconds, blocks):
    if not 0 < seconds <= 90 or not 1 <= blocks <= 40:
        raise ValueError("Invalid block clock")
    steps = max(blocks, int(np.ceil((seconds - 1e-6) / PERIOD)))
    return np.diff(np.rint(np.linspace(0, steps, blocks + 1))).astype(int)


class Search:
    """No warm starts across tasks. A previous solve can only seed its own corrections."""

    def __init__(
        self, key, mode, blocks, *, power_kw=None, wide=False, relaxed=False, local=False, seed=None
    ):
        if local and (key not in ("rx78", "zaku") or wide or mode == "jets"):
            raise ValueError("Local joint regions apply to the two bipeds")
        self.key = key
        self.mode = mode
        self.blocks = N = blocks
        self.power_kw = power_kw
        self.wide = wide
        self.relaxed = relaxed
        self.local = local
        self.seed = seed
        self.case = req, ch, c = load_case(ASSETS, key, 0)
        self.r = r = c.rig
        self.solve, self.ids, self.rhs = layout(
            r,
            ch,
            scenario(key)[2] * G0,
            mode,
            N,
            power_kw=power_kw,
            relaxed=relaxed,
            ankle=local and key == "rx78",
            seed=seed,
        )
        self.zero_force = mode == "jets" or (not relaxed and bool(np.all(r.bodies[self.ids] == 1)))

    def run(self, index, budget=9):
        key, mode, N = self.key, self.mode, self.blocks
        req, ch, c = self.case
        goal = Rotation.from_rotvec(DIRECTIONS[index] * np.pi / 6)
        req = replace(req, target=goal)
        r = self.r
        T = (
            {"rx78": 0.7, "zaku": 0.72, "ball": 3, "zeong": 3.2, "oggo": 3.2}[key]
            if mode != "jets"
            else 4.0
        )
        if self.seed is not None:
            T = self.seed.guess(key, index, N, self.power_kw)
        walls = Walls(r, N)
        mask = np.ones((len(self.ids), N))
        ticks = prev = None
        lo, hi = box(key, r, N, wide=self.wide, local=self.local)
        attempts = []
        for j in range(budget):
            p, prev, info = self.solve(
                goal, T, prev, ticks, mask, lo, hi, cuts=walls.cuts() if mode != "jets" else None
            )
            attempts.append(info)
            info["blocked"] = int((mask == 0).sum())
            if not np.isfinite(p.T) or not 0 < p.T <= 40 or info["residual"] > 0.005:
                info["reason"] = "Local solve infeasible or outside search horizon"
                break
            hit = walls.find(p)
            if hit:
                if mode != "jets" and j in (1, 3, 5, 7):
                    lo = 0.69 * lo + 0.31 * ch.x.q[:, None]
                    hi = 0.69 * hi + 0.31 * ch.x.q[:, None]
                    walls = Walls(r, N)
                    prev = None
                info["reason"] = "Approach to joint geometry"
                ticks = None
                continue
            if mode != "limbs" and plumes(key, req, r, p, self.ids, mask):
                info["reason"] = "Blocked jet"
                ticks = None
                continue
            if ticks is None or abs(p.T - ticks.sum() * PERIOD) > 1.0e-6:
                ticks = partition(p.T, N)
                info["reason"] = "Align control clock"
                continue
            if info["residual"] > 1.0e-5:
                info["reason"] = "Transcription residual"
                break
            try:
                plan, correction = close(p, goal, r, self.ids, self.rhs, static=self.zero_force)
                info["correction"] = correction
                program = Program.from_proposal(plan, r, self.ids)
                reads, z = verify(
                    key,
                    (req, ch, c),
                    mode,
                    program,
                    power_kw=self.power_kw,
                    com_limit=0.035 if self.relaxed else 0.0001,
                )
            except (ArithmeticError, ValueError, AssertionError) as exc:
                if isinstance(exc, AssertionError) and str(exc) != "Hardware limit":
                    raise
                info["reason"] = str(exc)
                if str(exc) in ("Hardware limit", "Power budget", "COM excursion"):
                    ticks = partition(p.T + PERIOD, N)
                    continue
                break
            return dict(attempts=attempts, passed=True, readings=reads, commands=program.export()), z
        return dict(attempts=attempts, passed=False), None
