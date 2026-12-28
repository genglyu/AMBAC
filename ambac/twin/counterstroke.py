"""Plan a free-fall tool motion while keeping a base at rest by AMBAC.

One subset of the joints must reach requested tool configurations. For
each infinitesimal segment, a second subset moves to cancel the tool's
angular momentum about the instantaneous system COM. Only applicable to
zero total angular momentum, with powered joints and no outside couples.
The path is a motor target. A separate MuJoCo rollout must still check
actual pose, actuator limits, self-contact, payload inertia and end drift.
"""

import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation

from ..spatial import Connection
from .path import Ref
from .slew import step


def compensate(connection, q0, commanded, target, weights, *, bias=None, intervals=100):
    """Integrate a line in the commanded coordinates with free counter-motion.

    weights are positive relative mobilities on the remaining axes. Set a
    weight to zero to leave that axis fixed. bias(q) is a preferred slope
    per unit progress on all axes, projected into the task null space.
    """
    q0 = np.asarray(q0, float)
    target = np.asarray(target, float)
    commanded = np.asarray(commanded)
    weights = np.asarray(weights, float)
    if (
        q0.shape != (connection.m.nu,)
        or commanded.ndim != 1
        or commanded.dtype.kind not in "iu"
        or commanded.size == 0
        or len(set(commanded)) != len(commanded)
        or commanded.min() < 0
        or commanded.max() >= q0.size
        or target.shape != commanded.shape
    ):
        raise ValueError("Expected a unique list of commanded joint indices and one target per joint")
    free = np.setdiff1d(np.arange(len(q0)), commanded)
    if (
        weights.shape != free.shape
        or np.any(weights < 0)
        or np.count_nonzero(weights) < 3
        or not np.isfinite(np.r_[weights, q0, target]).all()
        or type(intervals) is not int
        or intervals < 4
    ):
        raise ValueError("At least three independent counter-motion axes are needed")
    stroke = target - q0[commanded]

    def slope(s, y):
        q = q0.copy()
        q[commanded] += s * stroke
        q[free] = y
        B = connection.matrices(q)[:, 3:]
        A = B[:, free]
        U = weights[:, None] ** 2 * A.T
        preferred = np.zeros_like(y) if bias is None else np.asarray(bias(q), float)[free]
        preferred = np.where(weights > 0, preferred, 0.0)
        # Minimum weighted distance to the preferred velocity subject to
        # A y' + B_task q_task' = 0. No angular acceleration actuator.
        gram = A @ U
        if np.linalg.cond(gram) > 1.0e10:
            raise ArithmeticError("Insufficient independent angular momentum directions")
        return preferred - U @ np.linalg.solve(gram, B[:, commanded] @ stroke + A @ preferred)

    x = np.linspace(0.0, 1.0, intervals + 1)
    sol = solve_ivp(slope, (0.0, 1.0), q0[free], t_eval=x, method="DOP853", rtol=1.0e-11, atol=1.0e-12)
    if not sol.success:
        raise ArithmeticError(sol.message)
    q = np.tile(q0, (len(x), 1))
    q[:, free] = sol.y.T
    q[:, commanded] += x[:, None] * stroke
    ends = []
    for j in (0, -1):
        v = np.empty_like(q0)
        v[commanded] = stroke
        v[free] = slope(x[j], q[j, free])
        ends.append((1, v))
    return CubicSpline(x, q, bc_type=tuple(ends))


class Manipulation:
    """Equal-time, rest-to-rest segments. The base reference is for scoring."""

    def __init__(self, rig, q, commanded, targets, weights=None, *, bias=None):
        connection = Connection(rig.m)
        self.paths = []
        q = np.asarray(q, float)
        for goal in targets:
            if weights is None:
                end = q.copy()
                end[commanded] = goal
                arc = CubicSpline([0.0, 1.0], np.stack([q, end]))
            else:
                arc = compensate(connection, q, commanded, goal, weights, bias=bias)
            points = arc(np.linspace(0.0, 1.0, 201))
            if np.any(points < rig.range[0] - 1.0e-9) or np.any(points > rig.range[1] + 1.0e-9):
                raise ValueError("Tool or counter-motion path reaches a joint limit")
            self.paths.append(arc)
            q = arc(1.0)
        if not self.paths:
            raise ValueError("Supply at least one target")
        self.end = q

    def sample(self, t, T):
        N = len(self.paths)
        x = np.clip(np.asarray(t) * (N / T), 0.0, N)
        q, dq, ddq = [np.empty((len(t), len(self.end))) for _ in range(3)]
        for j, s in enumerate(self.paths):
            at = (x >= j) & ((x < j + 1) if j < N - 1 else True)
            a, b, c = step(x[at, None] - j)
            q[at] = s(a[:, 0])
            dq[at] = s(a[:, 0], 1) * b * (N / T)
            ddq[at] = (s(a[:, 0], 2) * b * b + s(a[:, 0], 1) * c) * (N / T) ** 2
        v = np.zeros((len(t), 3))
        return Ref(v, v, v, Rotation.identity(len(t)), v, v, q, dq, ddq)
