"""Constrained motion primitives and local inference for powered transfers.

The network proposes a motion, cost and phase law. The actual actuator limits
are ALWAYS checked before using it. Inference has no Torch dependency.
"""

from dataclasses import dataclass, replace
from time import perf_counter

import numpy as np
from scipy.optimize import brentq

from . import OUT
from .pace import RESERVE, Grid, Timed
from .path import Course, Path

DIR = OUT / "learning"
# Same end pose, attitude and COM reference. Bank and bow in degrees.
# Tilt can only vary during a flight, hence the bow amplitude.
STYLES = (
    ("sweep", 7.0, 0.0, 1.0, 1.0),
    ("bank", 15.0, 4.0, 0.62, 0.65),
    ("fold", 5.0, -6.0, 1.20, 0.85),
    ("reverse", 11.0, 2.0, -0.72, 0.72),
    ("economy", -7.0, 5.0, 0.38, 0.42),
    ("short", 10.0, -3.0, 0.36, 0.40),
    ("rigid", 7.0, 0.0, 0.0, 0.0),
)
RIGS = (("rx78", "native"), ("zaku", "native"), ("zaku", "kit"))
N = 65
COUNT = 14
CHECK = 151
DOMAIN = np.array([[50, 112], [0.20, 0.62], [-0.10, 0.14]])
SEED = 20261227


@dataclass(frozen=True)
class Loss:
    """Nondimensional time, equivalent propellant and positive joint work."""

    time: float = 1.0
    fuel: float = 0.40
    work: float = 0.15

    def __post_init__(self):
        if (
            min(self.fuel, self.work) < 0
            or self.time <= 0
            or not np.all(np.isfinite([self.time, self.fuel, self.work]))
        ):
            raise ValueError("Time weight must be positive. Other weights must be nonnegative.")

    def total(self, seconds, m, W):
        return self.time * seconds / 30.0 + self.fuel * m / 1000.0 + self.work * W / 300.0

    def value(self, T, m, W):
        """Teacher metrics omit the powered settling interval."""
        return self.total(T + 3.0, m, W)

    def score(self, metrics):
        return self.value(*np.moveaxis(np.asarray(metrics), -1, 0))

    def dilation(self, metrics):
        """Best slower clock for one continuous-time, fixed-shape trajectory.

        For t -> a*t, wrench and torque scale with a**-2. Scalar impulse
        scales with a**-1 and positive motor work with a**-2. The allocator
        may redistribute jets and feedback is discrete, so measure again
        on the actual rollout after rounding to a 40 ms control tick.
        """
        T, m, W = metrics
        A = self.time * T / 30.0
        B = self.fuel * m / 1000.0
        C = self.work * W / 300.0
        if A <= 0 or min(B, C) < 0 or not np.isfinite([A, B, C]).all():
            raise ValueError("Invalid transfer metrics")
        if A >= B + 2 * C:
            return 1.0

        def slope(a):
            return A - (B + 2 * C / a) / a**2

        return float(brentq(slope, 1.0, 1.0 + np.sqrt(B / A) + np.cbrt(2 * C / A)))

    def rank(self, metrics, *, relax_time=False):
        if not relax_time:
            return self.score(metrics)
        ratio = np.array([self.dilation(row) for row in metrics])
        return self.score(metrics * np.column_stack([ratio, 1 / ratio, 1 / ratio**2]))


PREFERENCES = {"fast": Loss(1, 0.07, 0.04), "balanced": Loss(), "saving": Loss(1, 0.85, 0.65)}


def condition(key, variant, c):
    return 2 * RIGS.index((key, variant)) + c.turns - 1


def features(c):
    return (np.array([c.length, c.side, c.wave]) - DOMAIN[:, 0]) / (
        DOMAIN[:, 1] - DOMAIN[:, 0]
    ) * 2.0 - 1.0


def course(group, x):
    length, side, wave = DOMAIN[:, 0] + (np.asarray(x) + 1.0) * 0.5 * (DOMAIN[:, 1] - DOMAIN[:, 0])
    return Course(length=float(length), side=float(side), wave=float(wave), turns=1 + int(group) % 2)


def motion(c, i):
    name, bank, bow, legs, arms = STYLES[i]
    return replace(c, bank=bank, bow=bow, steer=legs, arms=arms, fixed=name == "rigid")


def restrict(rig, c):
    if c.turns not in (1, 2) or (abs(features(c)) > 1.0 + 1.0e-8).any():
        raise ValueError("Outside the trained transfer domain")
    if (
        c.shared
        or c.fixed
        or c.deploy
        or c.weave
        or c.face is not None
        or c.posture is not None
        or c.tilt
        or c.correction
        or c.lateral
    ):
        raise ValueError("Only route geometry and global bearing/climb are network inputs")
    if rig.variant not in ("native", "kit") or rig.bank != rig.data["budgets"]["rcs_total_N"]:
        raise ValueError("Untrained hardware configuration")
    if rig.blocked:
        raise ValueError("The learned policy assumes standard working jets")
    return condition(rig.key, rig.variant, c)


def check(grid, c):
    peak = grid.assess(c)
    if not np.isfinite(peak) or peak <= 0:
        raise ValueError("No nonzero demand")
    return c * ((1.0 - RESERVE) / peak), peak


def solve_style(rig, c, i, *, n=N, count=COUNT, verify=CHECK):
    path = Path(rig.key, motion(c, i))
    grid = Grid(rig, path, n=n, count=count)
    coef, iterations, uniform = grid.solve()
    validation = Grid(rig, path, n=verify, count=count)
    coef, peak = check(validation, coef)
    return coef, np.array(validation.metrics(coef)), dict(rounds=iterations, uniform=uniform, peak=peak)


def enumerate_styles(rig, c):
    rows = [solve_style(rig, c, i) for i in range(len(STYLES))]
    return np.array([r[0] for r in rows]), np.array([r[1] for r in rows])


def targets(coefs, cost):
    # The rigid case has identically zero work. log1p stays well conditioned.
    return np.concatenate([np.log(coefs), np.log1p(cost)], axis=-1)


def unpack(y):
    logits = y.reshape(len(STYLES), COUNT + 3)
    coef = np.exp(logits[:, :COUNT])
    cost = np.maximum(0, np.expm1(logits[:, COUNT:]))
    cost[-1, 2] = 0.0
    return coef, cost


class Network:
    def __init__(self, source):
        with np.load(source, allow_pickle=False) as f:
            self.weights = {k: v.copy() for k, v in f.items()}

    def __call__(self, group, x):
        a = self.weights
        for i in range(int(a["depth"])):
            x = x @ a[f"W{i}"][group] + a[f"b{i}"][group]
            if i + 1 < int(a["depth"]):
                x = np.tanh(x)
        return x * a["std"][group] + a["avg"][group]


class Planner:
    def __init__(self, weights=DIR / "policy.npz"):
        self.net = Network(weights)

    def predict(self, rig, c):
        group = restrict(rig, c)
        return unpack(self.net(group, features(c)))

    def propose(
        self, rig, c, loss=Loss(), *, refine=False, verify=CHECK, allow_rigid=True, relax_time=False
    ):
        start = perf_counter()
        coefs, est = self.predict(rig, c)
        scores = loss.rank(est, relax_time=relax_time)
        i = int(np.argmin(scores if allow_rigid else scores[:-1]))
        stamp = perf_counter()
        path = Path(rig.key, motion(c, i))
        coef = coefs[i]
        if refine:
            coef = Grid(rig, path, n=N, count=COUNT).solve()[0]
        validation = Grid(rig, path, n=verify, count=COUNT)
        coef, peak = check(validation, coef)
        ratio = loss.dilation(validation.metrics(coef)) if relax_time else 1.0
        timed = Timed(path, coef / ratio**2)
        report = dict(
            style=STYLES[i][0],
            index=i,
            predicted=est[i].tolist(),
            peak_before=peak,
            refined=refine,
            dilation=ratio,
            proposal_ms=(stamp - start) * 1000,
            plan_ms=(perf_counter() - start) * 1000,
        )
        return timed, report
