"""Small shape corrections on a sensor-identified model at zero momentum.

The linearized projection only proposes joint motions. A branch that misses a
constraint in its forward simulation is rejected, regardless of this residual.
"""

from copy import deepcopy

import mujoco as mj
import numpy as np

from ....spatial import Connection, integrate
from ....steering import differential, right_jacobian
from ...contact import enable
from ...slew import omega
from ..spline_clock import clamped

BUFFER = 0.018
LIMIT = 0.014


def clearance_rows(model, origin, control, basis):
    """One separation gradient per pair per sample near the buffered surface."""
    data = mj.MjData(model)
    jacobian = np.empty((3, model.nv))
    rows = []
    offsets = []
    for weights in basis:
        data.qpos[7:] = origin + weights @ control
        mj.mj_fwdPosition(model, data)
        closest = {}
        for contact in data.contact:
            pair = tuple(contact.geom)
            if pair in closest and closest[pair][0] <= contact.dist:
                continue
            normal = contact.frame[:3]
            i, j = model.geom_bodyid[contact.geom]
            mj.mj_jac(model, data, jacobian, None, contact.pos, j)
            relative = normal @ jacobian[:, 6:]
            mj.mj_jac(model, data, jacobian, None, contact.pos, i)
            relative -= normal @ jacobian[:, 6:]
            row = np.outer(weights, relative).ravel()
            if row @ row > 1e-10:
                closest[pair] = (contact.dist, row)
        for h, row in closest.values():
            rows.append(row)
            offsets.append(BUFFER - h)
    return np.array(rows).reshape(-1, control.size), np.array(offsets)


def bounded_step(control, metric, jac, error, obstacle, low, high):
    """Weighted right inverse with a limited exchange of active constraint rows.

    The covariance couples adjacent knots and favours a common change of range.
    No square matrix of size (joints * control points) needs to be formed.
    """
    m, n = control.shape
    matrix = jac
    rhs = -error
    normals, gaps = obstacle
    flat = control.ravel()
    removed = 0
    for _ in range(40):
        columns = (metric @ matrix.reshape(-1, m, n)).reshape(-1, control.size).T
        columns += 0.12 * np.outer(flat, matrix @ flat)
        weights = np.linalg.solve(matrix @ columns + np.eye(len(matrix)) * 1e-8, rhs)
        change = columns @ weights
        pos = control + change.reshape(m, n)
        scores = (low - pos, pos - high, gaps - normals @ change)
        peaks = [float(np.max(a, initial=0.0)) for a in scores]
        which = int(np.argmax(peaks))
        if peaks[which] <= 5e-5:
            if removed >= 4 or np.min(weights[3:], initial=0.0) >= -0.001:
                break
            cut = 3 + int(np.argmin(weights[3:]))
            matrix = np.delete(matrix, cut, axis=0)
            rhs = np.delete(rhs, cut)
            removed += 1
            continue
        index = int(np.argmax(scores[which]))
        if which == 2:
            row, value = normals[index], gaps[index]
        else:
            sign = 1 if which == 0 else -1
            row = np.zeros(control.size)
            row[index] = sign
            value = sign * ((low if which == 0 else high) - control).ravel()[index]
        if any(np.array_equal(row, old) for old in matrix[3:]):
            break
        matrix = np.vstack([matrix, row])
        rhs = np.r_[rhs, value]
    if not np.isfinite(change).all():
        raise ArithmeticError("Nonfinite path update")
    return change.reshape(m, n)


def refine(model, origin, control, basis, curve):
    """Refine both sides of near local minima, with the exact clamped basis."""
    d = mj.MjData(model)
    model.pair_margin[:] = 0.080
    distances = {}
    for i, angles in enumerate(origin + basis @ control):
        d.qpos[7:] = angles
        mj.mj_fwdPosition(model, d)
        if d.ncon:
            for c in d.contact:
                key = tuple(c.geom)
                if key not in distances:
                    distances[key] = np.full(len(basis), 1.0)
                values = distances[key]
                values[i] = min(values[i], c.dist)
    model.pair_margin[:] = BUFFER + 0.020
    if not distances:
        return basis
    near = np.zeros(len(basis), dtype=bool)
    for values in distances.values():
        edges = np.r_[1.0, values, 1.0]
        near |= (values < 0.08) & (values <= edges[:-2]) & (values <= edges[2:])
    intervals = np.flatnonzero(near[:-1] | near[1:])
    interior = ((intervals[:, None] + np.arange(1, 16) / 16) / (len(basis) - 1)).ravel()
    return np.vstack((basis, curve(interior)))


def correct(offsets, body, origin, rotation, *, dense=True, pattern=None):
    """Match the estimated turn by changing only the surviving shape coordinates."""
    conn = Connection(body.m)
    model = enable(deepcopy(body.craft)).plant.model
    model.pair_margin[:] = BUFFER + 0.020
    m = len(offsets)
    span = body.high - body.low
    low = body.low - origin + LIMIT * span
    high = body.high - origin - LIMIT * span
    control = np.clip(offsets, low, high)
    layout = pattern if pattern is not None else np.eye(m)
    curve = clamped(layout)

    def table(multiplier):
        points = np.linspace(0, 1, 1 + multiplier * len(layout))
        return np.stack([curve(points, i) for i in range(3)])

    coarse = table(6)
    fine = table(24)
    test = table(12)[0]
    difference = np.diff(np.eye(m + 1), axis=0)[:, 1:]
    precision = np.eye(m) + 6 * difference.T @ difference
    precision[-1, -1] += 2
    metric = np.linalg.inv(precision)
    history = []
    best = None
    for index in range(9):
        q = origin + fine[0] @ control
        v = fine[1] @ control
        error = (rotation.inv() * integrate(omega(conn, q, v))).as_rotvec()
        angle = float(np.rad2deg(np.linalg.norm(error)))
        samples = refine(model, origin, control, test, curve) if dense else test
        pairs = clearance_rows(model, origin, control, samples)
        deficit = float(np.max(pairs[1], initial=0.0))
        history.append(dict(error_deg=angle, gap_deficit_m=deficit))
        score = angle + 180 * (max(deficit - 0.0005, 0.0) if dense else deficit)
        if best is None or score < best[0]:
            best = (score, control)
        if (
            angle < (0.00025 if dense else 0.025) and deficit < (0.0005 if dense else 0.002)
        ) or index == 8:
            break
        _, derivative = differential(conn, origin + coarse[0] @ control, coarse[1] @ control, coarse)
        jac = np.linalg.solve(right_jacobian(error), derivative)
        step = bounded_step(control, metric, jac, error, pairs, low, high)
        if dense:
            step /= max(1.0, float(np.max(abs(step))) / 0.44)
        control = np.clip(control + step, low, high)
    return best[1], history


class TrimClearance:
    """Steer final attitude corrections away from nearby boxes in the null space.

    A local linearization, not a collision proof. Surface acceleration also
    contains curvature terms. The independent verifier checks the actual motion.
    """

    def __init__(self, body):
        self.model = m = enable(deepcopy(body.craft)).plant.model
        m.pair_margin[:] = 0.10
        self.data = mj.MjData(m)
        self.jac = np.empty((3, m.nv))

    def geometry(self, q, cutoff=None):
        m, d = self.model, self.data
        d.qpos[7:] = q
        mj.mj_fwdPosition(m, d)
        # Skip Jacobians only when no registered contact could affect this query.
        if not d.ncon or (cutoff is not None and d.contact.dist.min() >= cutoff):
            return
        jac = self.jac
        for c in d.contact:
            if cutoff is not None and c.dist >= cutoff:
                continue
            a, b = m.geom_bodyid[c.geom]
            mj.mj_jac(m, d, jac, None, c.pos, b)
            row = c.frame[:3] @ jac[:, 6:]
            mj.mj_jac(m, d, jac, None, c.pos, a)
            row -= c.frame[:3] @ jac[:, 6:]
            if row @ row > 1e-10:
                yield c.dist, row

    def project(self, body, state, torque):
        rows = list(self.geometry(state.q[7:]))
        if not rows:
            return torque
        M, f = body.dynamics(state)
        K = -np.linalg.solve(M[:6, :6], M[:6, 6:])
        offset = np.linalg.solve(M[:6, :6], f[:6])
        A = K[3:]
        H = M[6:, 6:] + M[6:, :6] @ K
        a = np.linalg.solve(H, torque + f[6:] - M[6:, :6] @ offset)
        P = np.eye(body.n) - np.linalg.pinv(A, rcond=1e-9) @ A
        G = np.stack([row for _, row in rows])
        gap = np.array([d for d, _ in rows])
        # Aim for 16 mm of space. Dampen motion towards the obstacle.
        rhs = 81 * (0.016 - gap) - 18 * (G @ state.v[6:])
        delta = np.zeros_like(a)
        for _ in range(8):
            violation = rhs - G @ (a + delta)
            j = int(np.argmax(violation))
            if violation[j] < 1e-9:
                break
            direction = P @ G[j]
            if direction @ direction < 1e-9:
                break
            delta += direction * (violation[j] / (direction @ direction))
        if not np.isfinite(delta).all() or np.linalg.norm(A @ delta) > 1.0e-7:
            raise ArithmeticError("Unstable terminal geometry correction")
        return torque + H @ delta
