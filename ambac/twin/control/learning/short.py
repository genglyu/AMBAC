"""Regularized correction to the initial-Jacobian action costs, conditional on observed contact."""

from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from ..adaptive.adviser import Adviser, interface
from ..adaptive.features import NAMES, approximate, describe
from ..adaptive.policy import repertoire
from ..gate import digest
from ..packet import frozen

RIDGE = 20.0
WIDTH = 160


def contact(x):
    if x.shape != (len(NAMES),) or not np.isfinite(x).all():
        raise ValueError("Bad response features")
    return tuple(x[8:10]) in ((1.0, 0.0), (0.0, 1.0))


@lru_cache(maxsize=512)
def basis(features):
    """Six rows. Centering removes action-independent offsets, including the settle cost."""
    x = np.asarray(features, dtype=float)
    if not contact(x):
        raise ValueError("No contact calibration")
    # Compress [1, push, tow, push+tow] by an isometry on the two possible
    # observations. The other features are the public force target and
    # observed line speed and estimated initial force.
    load = [np.sqrt(2.5), (x[8] - x[9]) / np.sqrt(2), x[10] / 2000, x[16], x[14] / 2300]
    rows = []
    for i in range(6):
        j, k = i % 3, i // 3
        scale = 1 + 0.5 * k
        travel, work, effort, speed, gap, fast, slow = x[21 + 7 * j : 28 + 7 * j]
        z = np.array(
            [
                1,
                k,
                travel,
                work / 20000 / scale**2,
                effort / scale**2,
                speed / scale,
                gap,
                (slow if k else fast) - scale * 0.64,
            ]
        )
        rows.append(np.kron(np.r_[z, np.kron(z, np.eye(3)[j])], load))
    design = np.asarray(rows)
    return frozen(design - design.mean(axis=0), (6, WIDTH))


def residual(x, rows):
    actions = list(repertoire(True))
    if not contact(x) or [r["action"] for r in rows] != [a.name for a in actions]:
        raise ValueError("A complete six-branch contact rehearsal is required")
    if any(r["outcome"] != "success" for r in rows):
        return None
    delta = np.asarray([r["cost"] for r in rows], float) - approximate(x)
    return frozen(delta - delta.mean(), (6,))


def propose(x, weights):
    raw = approximate(x)
    gain = basis(tuple(x)) @ weights if contact(x) else np.zeros(6)
    return int(np.argmin(raw + gain)), dict(applied=contact(x), gain=gain.tolist())


@dataclass(frozen=True)
class FeedbackPrior(Adviser):
    """A learned correction can nominate one member of the same six alternatives."""

    weights: np.ndarray

    @classmethod
    def build(cls, rows):
        weights = np.zeros(WIDTH)
        if rows:
            x = np.vstack([basis(tuple(r["key"])) for r in rows])
            d = np.asarray([r["delta"] for r in rows], float)
            if (
                d.shape != (len(rows), 6)
                or not np.isfinite(d).all()
                or np.max(abs(d.mean(axis=1))) > 1e-8
            ):
                raise ValueError("Malformed cost memory")
            weights = np.linalg.solve(x.T @ x + RIDGE * np.eye(WIDTH), x.T @ d.ravel())
        model = digest(dict(interface=interface(), ridge=RIDGE, rows=list(rows)))
        identity = digest(dict(model=model, weights=weights.tolist()))
        return cls("local_residual", identity, model, None, None, (), frozen(weights, (WIDTH,)))

    def propose(self, body, state, goal, force):
        x = describe(body, state, goal, force)
        i, extra = propose(x, self.weights)
        return list(repertoire(body.fixture.contact))[i], self.record() | extra | dict(
            input=digest(x.tolist())
        )
