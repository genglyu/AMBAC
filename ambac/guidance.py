"""Propose and shoot coupled rest-to-rest maneuvers on SO(3)."""

from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation as Rot

from .spatial import HIGH, LOW, NQ

MODEL = Path(__file__).resolve().parents[1] / "models" / "spatial.npz"
STRAIGHT = np.zeros((3, NQ))


@lru_cache(maxsize=2)
def weights(path=MODEL):
    with np.load(path, allow_pickle=False) as data:
        return dict(data)


def proposal(rv_deg):
    """Raw inverse policy. Reverse the desired axis to reverse the path."""
    state = weights()
    x = np.array([rv_deg, -np.asarray(rv_deg)]) / state["scale"]
    for i in range(3):
        x = x @ state[f"w{i}"].T + state[f"b{i}"]
        if i != 2:
            x = np.tanh(x)
    k = STRAIGHT.copy()
    k[:2] = LOW + (HIGH - LOW) / (1.0 + np.exp(-x))
    return k


def size(target):
    return float(np.linalg.norm(target.as_rotvec(degrees=True) / weights()["scale"]))


def _jacobian(connection, keys, indices, resolution=40):
    # A finite-step linearization is used only in proposal refinement. All
    # accepted trajectories are integrated again at much higher resolution.
    inc = 1.0e-5
    base = connection.geometric(keys, resolution)
    cols = []
    test = keys.copy()
    for i in indices:
        test.flat[i] += inc
        cols.append((base.inv() * connection.geometric(test, resolution)).as_rotvec() / inc)
        test.flat[i] -= inc
    return np.stack(cols, axis=1)


def correct(connection, initial, goal, *, closed=True, maxiter=14, lock_bends=False):
    """Bounded damped Newton solve, including noncommuting finite rotations."""
    keys = initial.copy()
    indices = np.arange(2 * NQ) if closed else np.arange(2 * NQ, 3 * NQ)
    if lock_bends:
        keys[:, 2::3] = 0.0
        indices = indices[indices % 3 != 2]
    low = LOW[indices % NQ]
    high = HIGH[indices % NQ]
    jac = None
    for i in range(maxiter):
        n = 80 if i < 2 else 160
        error = (connection.geometric(keys, n).inv() * goal).as_rotvec()
        if np.linalg.norm(error) < 5.0e-5:
            break
        jac = _jacobian(connection, keys, indices)
        x = keys.ravel()[indices]
        # The smallest correction within the joint box. Keep exact boundary
        # values for optimal solutions using only selected joints.
        A = np.vstack([jac, 1.0e-4 * np.eye(len(indices))])
        delta = lsq_linear(
            A, np.r_[error, np.zeros(len(indices))], bounds=(low - x, high - x), method="bvls"
        ).x
        if np.linalg.norm(delta) > 2.0:
            delta *= 2.0 / np.linalg.norm(delta)
        keys.ravel()[indices] = np.clip(x + delta, low, high)
        if np.linalg.norm(delta) < 1.0e-8:
            break
    # Reuse the local derivative for the last few digits.
    for i in range(7):
        error = (connection.geometric(keys, 640).inv() * goal).as_rotvec()
        if np.linalg.norm(error) < 3.0e-10:
            return keys
        if np.linalg.norm(error) > 0.003:
            break
        if jac is None or i in (1, 4):
            jac = _jacobian(connection, keys, indices, 80)
        x = keys.ravel()[indices]
        delta = lsq_linear(jac, error, bounds=(low - x, high - x), method="bvls").x
        keys.ravel()[indices] = np.clip(x + delta, low, high)
    if np.linalg.norm(error) > 5.0e-8:
        raise ValueError("Unreachable with this shape seed")
    return keys


def seed(target):
    f = size(target)
    if f < 1.0e-12:
        return STRAIGHT.copy()
    # At the origin the geometric phase is quadratic in movement amplitude.
    # Shrink both pulses together instead of performing a full zero-turn loop.
    if f < 0.32:
        return np.sqrt(f / 0.32) * proposal(target.as_rotvec(degrees=True) * 0.32 / f)
    return proposal(target.as_rotvec(degrees=True))


def loop(connection, target, *, cycles=None, lock_bends=False):
    """Find one closed shape. Repetition composes exact roots on SO(3)."""
    if size(target) < 1.0e-12:
        return STRAIGHT.copy(), 1
    if cycles is None:
        first = max(1, int(np.ceil(size(target) / 2.45)))
        last = int(np.ceil(size(target) * 1.15)) + 2
    else:
        first, last = cycles, cycles
    for count in range(first, last + 1):
        arc = Rot.from_rotvec(target.as_rotvec() / count)
        try:
            return correct(connection, seed(arc), arc, lock_bends=lock_bends), count
        except ValueError:
            continue
    raise ValueError("No closed shape found at this cycle count")


def finish_seed(connection, target):
    """One-way motion with all 12 final angles free, but all rates zero."""
    mat = connection.matrices(np.zeros((1, NQ)))[0]
    J = -np.linalg.solve(mat[:, :3], mat[:, 3:])
    # Lower the cost of the light distal links. This allows elbow and knee
    # bends to share the task with the more heavily loaded hips and shoulders.
    costs = np.diag([1.0, 1.0, 0.5] * 2 + [2.7, 2.7, 0.8] * 2)
    k = STRAIGHT.copy()
    k[-1] = lsq_linear(
        np.vstack([J, 0.012 * costs]),
        np.r_[target.as_rotvec(), np.zeros(NQ)],
        bounds=(LOW, HIGH),
        method="bvls",
    ).x
    return k


def finish(connection, target, lock_bends=False):
    return correct(
        connection, finish_seed(connection, target), target, closed=False, lock_bends=lock_bends
    )


def repair_clearance(connection, keys, goal, margin=0.01):
    """Nudge a closed gesture out of a collision along the local clearance
    gradient. Re-shoot the attitude after each correction and find the new
    closest approach. The plant must still pass full forward verification.
    """
    import mujoco as mj

    from .simulate import clearance
    from .spatial import basis, path

    m = connection.m
    d = mj.MjData(m)
    n = 1600
    poses = np.broadcast_to(m.qpos0, (n + 1, m.nq)).copy()
    k = keys.copy()
    for _ in range(16):
        poses[:, 7:] = path(k, n)[0]
        dist, at = clearance(m, poses, 1, witness=True)
        i, a, b = at

        def distance(q, a=a, b=b):
            d.qpos[7:] = q
            mj.mj_fwdPosition(m, d)
            return mj.mj_geomDistance(m, d, a, b, 1.0, None)

        around = basis(np.clip((i + np.linspace(-1, 1, 81)) / n, 0.0, 1.0))[0]
        values = [distance(row @ k) for row in around]
        marker = around[np.argmin(values)]
        dist = min(values)
        if dist >= margin:
            return k
        gradient = np.zeros(NQ)
        for j, delta in enumerate(np.eye(NQ) * 1.0e-5):
            gradient[j] = (distance(marker @ k + delta) - distance(marker @ k - delta)) / (2.0e-5)
        normal = marker[:2, None] * gradient[None, :]
        # Overshoot the linearized margin to allow for attitude re-projection.
        shift = 1.8 * (1.5 * margin - dist) * normal / max(1.0e-10, np.sum(normal**2))
        k[:2] = np.clip(k[:2] + shift, LOW, HIGH)
        k = correct(connection, k, goal)
    raise ValueError("Could not restore clearance")
