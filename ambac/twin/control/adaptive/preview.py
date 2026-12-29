"""Short-horizon correction of a free turn before joint redundancy is lost.

Only feedback estimates from previous ticks and the present one enter the
mass fit. The new inertia belongs to the local predictor, never to the plant,
the tracker, or the approval channel. No future reference is a motor command.
"""

import mujoco as mj
import numpy as np

from ....spatial import Connection
from ....steering import differential
from ..spline_clock import clamped
from .body import PERIOD, STEP
from .policy import attitude, inertial_projection

HORIZONS = (120, 72, 48, 22)
WINDOW = 15


def driver(body, state, q, v, target):
    """Inverse dynamics tracking of a position/velocity reference at 25 Hz."""
    ddq = (target - v) / PERIOD
    ddq += 18 * (v - state.v[6:]) + 100 * (q - state.q[7:])
    matrix, bias = body.dynamics(state)
    dv = np.linalg.solve(matrix[:6, :6], bias[:6] - matrix[:6, 6:] @ ddq)
    return matrix[6:, 6:] @ ddq + matrix[6:, :6] @ dv - bias[6:]


def bend(body, guard, q, v, error):
    """Four clamped B-spline control vectors, with an active set of nearby boxes."""
    T = (len(q) - 1) * PERIOD
    curve = clamped(np.eye(4))
    t = np.linspace(0, 1, len(q))
    B = np.stack([curve(t, k) for k in range(3)])
    _, matrix = differential(Connection(body.m), q, v * T, B)
    diff = np.diff(np.eye(4), axis=0)
    precision = np.eye(4) + diff.T @ diff
    # Prefer earlier changes over a large final displacement.
    precision[-1, -1] += 4.0
    inv = np.linalg.inv(precision)
    rhs = -error
    normals = []
    bounds = []
    for k in range(2, len(q), 2):
        for gap, row in guard.geometry(q[k], 0.045):
            if gap < 0.045:
                normals.append(np.outer(B[0, k], row).ravel())
                bounds.append(min(0.013, gap) - gap)
    G = np.array(normals).reshape(-1, 4 * body.n)
    bound = np.array(bounds)
    for step in range(10):
        normal = (inv @ matrix.reshape(-1, 4, body.n)).reshape(len(matrix), -1).T
        d = normal @ np.linalg.solve(matrix @ normal + 1e-10 * np.eye(len(matrix)), rhs)
        residual = bound - G @ d
        if np.max(residual, initial=0.0) < 1e-6 or step == 9:
            break
        j = int(np.argmax(residual))
        rhs = np.r_[rhs, bound[j]]
        matrix = np.vstack((matrix, G[j]))
        bound[j] = -np.inf
    position, velocity = B[:2] @ d.reshape(4, body.n)
    scale = 1 / max(1.0, np.max(abs(position)) / 0.020)
    return scale * position, (scale / T) * velocity


def predict(body, nominal, control, state, reference, rates, guard=None):
    """Roll out only the remaining shape on private copies. Optional candidate checks."""
    x = inertial_projection(body, state)
    body.reset(x)
    q = [x.q[7:]]
    v = [x.v[6:]]
    gap = 0.1
    for j in range(len(reference) - 1):
        u = driver(control, x, reference[j], rates[j], rates[j + 1])
        if not np.isfinite(u).all() or (abs(u) > nominal.effort).any():
            return None
        x = body.step(u)
        if guard is not None:
            a = x.q[7:]
            if (
                (a <= nominal.low).any()
                or (a >= nominal.high).any()
                or (abs(x.v[6:]) > nominal.speed).any()
            ):
                return None
            gap = min(gap, min((h for h, _ in guard.geometry(a, gap)), default=0.1))
            if gap < 0.008:
                return None
        q.append(x.q[7:])
        v.append(x.v[6:])
    return attitude(x), np.asarray(q), np.asarray(v), float(gap)


def interior_gap(guard, q, v):
    """Test 15 interior states per command using cubic Hermite interpolation.

    This is a sampled veto of a proposed change only. It must neither certify
    clearance at all times nor replace independent execution evidence.
    """
    s = np.arange(1, 16, dtype=float)[:, None] / 16
    # Flatten interval-major to keep the witness time unambiguous.
    bases = np.hstack(
        (
            1 - 3 * s * s + 2 * s**3,
            3 * s * s - 2 * s**3,
            PERIOD * s * (1 - s) ** 2,
            PERIOD * s * s * (s - 1),
        )
    )
    samples = bases @ np.stack([q[:-1], q[1:], v[:-1], v[1:]], axis=1)
    m, d = guard.model, guard.data
    gap, at = 0.1, None
    for i, angles in enumerate(samples.reshape(-1, q.shape[-1])):
        d.qpos[7:] = angles
        mj.mj_fwdPosition(m, d)
        if d.ncon:
            value = float(d.contact.dist.min())
            if value < gap:
                gap, at = value, (i // 15 + (i % 15 + 1) / 16) * PERIOD
    return gap, at


class Preview:
    def __init__(self, body, *, interleave=False):
        self.interleave = interleave
        if body.fixture.contact:
            raise ValueError("Only an isolated body can use the fixed COM condition")
        self.nominal = body
        self.data = mj.MjData(body.m)
        names = []
        if body.damage:
            names.append(body.damage[0])
        if body.payload:
            names.append("cargo")
        self.names = names
        self.parts = [body.m.body(name).id for name in names]
        self.samples = []

    def observe(self, state):
        """First moment and positions of the unresolved links, from measured poses."""
        m = self.nominal.m
        self.data.qpos[:] = state.q
        mj.mj_fwdKinematics(m, self.data)
        positions = self.data.xipos
        self.samples.append((m.body_mass @ positions, positions[self.parts].copy()))

    def estimate(self):
        """Remove the constant unknown first moment. Fit the previously located links only."""
        b = self.nominal.replica(step=STEP)
        if not self.parts:
            return b, {}
        c = np.stack([s[0] for s in self.samples])
        p = np.stack([s[1] for s in self.samples])
        rhs = (c.mean(axis=0) - c).ravel()
        matrix = (p - p.mean(axis=0)).transpose(0, 2, 1).reshape(-1, len(self.parts))
        correction, _, _, s = np.linalg.lstsq(matrix, rhs, rcond=None)
        mass = b.m.body_mass[self.parts]
        if s[-1] < 0.05 or np.max(abs(correction / mass)) > 0.10:
            return b, {}
        b.m.body_mass[self.parts] += correction
        b.m.body_inertia[self.parts] *= (1 + correction / mass)[:, None]
        mj.mj_setConst(b.m, b.d)
        b.mass = b.m.body_mass.sum()
        return b, dict(zip(self.names, correction.tolist(), strict=True))

    def schedule(self, controller, i, state):
        self.observe(state)
        left = controller.choice.count - i
        if left not in HORIZONS or i < WINDOW:
            return None
        record = dict(at_s=float(state.t), remaining=left, samples=len(self.samples), applied=False)
        try:
            if controller.choice.keep_inertia:
                b, change = self.nominal.replica(step=STEP), {}
            else:
                b, change = self.estimate()
            record.update(delta_kg=change)
            control = self.nominal.replica(step=STEP)
            reference, rates = controller.q[i:], controller.v[i:]
            baseline = predict(b, self.nominal, control, state, reference, rates)
            if baseline is None:
                return record | dict(kept="outside_baseline")
            end, q, v, _ = baseline
            error = (controller.goal.inv() * end).as_rotvec()
            before = float(np.linalg.norm(error))
            record.update(predicted_deg=float(np.rad2deg(before)))
            if before < 1e-5:
                return record | dict(kept="small_error")
            dq, dv = bend(b, controller.guard, q, v, error)
            if not np.isfinite(dq).all() or not np.isfinite(dv).all():
                return record | dict(kept="nonfinite_change")
            tested = predict(
                b, self.nominal, control, state, reference + dq, rates + dv, controller.guard
            )
            if tested is None:
                return record | dict(kept="outside_limits")
            after = (controller.goal.inv() * tested[0]).magnitude()
            record.update(revised_deg=float(np.rad2deg(after)), sampled_gap_m=tested[3])
            if after >= before:
                return record | dict(kept="no_gain")
            if self.interleave:
                gap, at = interior_gap(controller.guard, tested[1], tested[2])
                record.update(
                    interior_gap_m=gap, interior_at_s=None if at is None else float(state.t + at)
                )
                if gap < 0.008:
                    return record | dict(kept="interior_clearance")
        except (ArithmeticError, np.linalg.LinAlgError):
            return record | dict(kept="indeterminate")
        # An accepted reference still goes through the regular per-tick servo,
        # platform limits and independent whole-episode verification.
        reference += dq
        rates += dv
        return record | dict(applied=True, maximum_rad=float(np.max(abs(dq))))
