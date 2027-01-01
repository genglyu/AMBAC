"""Closed AMBAC cycles, optional learned open finish and continuous transfers."""

import copy
from functools import lru_cache

import numpy as np
from scipy.optimize import root
from scipy.spatial.transform import Rotation

from ..spatial import integrate
from .clearance import audit
from .common import D2R
from .path import Ref, ready
from .slew import SCALE, Inverse, Stroke, omega, trajectory

FOLD = np.deg2rad([40, 23, 0, 23] * 2 + [6, 22, -22, 58, 0, -26] * 2)


def effect(inv, keys, n):
    q, v, _ = trajectory(inv.q0, keys, np.linspace(0.0, 1.0, n + 1))
    return integrate(omega(inv.conn, q, v))


@lru_cache(maxsize=16)
def directions(inv, amplitude):
    # At zero antisymmetric component the whole path is traversed forwards
    # then backwards. Differentiate the net 3-D rotation at that retracing.
    low, high = inv.rig.range
    reserve = 0.15 * (high - low)
    A = np.clip(amplitude * FOLD, low + reserve - inv.q0, high - reserve - inv.q0)
    h = 0.0002
    C = np.stack([effect(inv, [A, b], 32).as_rotvec() / h for b in np.eye(20) * h], axis=1)
    t = np.linspace(0.001, 0.999, 200)
    g = (1 - t * t) ** 3
    pose = inv.q0 + g[:, None] * A
    margin = np.minimum(pose - low, high - pose) - 0.10 * (high - low)
    D = np.min(margin / (4 * t * g)[:, None], axis=0)
    if np.any(D <= 0) or np.linalg.matrix_rank(C) < 3:
        raise ArithmeticError("Invalid closed stroke basis")
    K = D[:, None] * np.linalg.pinv(C * D)
    return A, K


def closed(inv, vec):
    """Solve for a repeatable, symmetric-in-time departure and asymmetric return.
    If a candidate exceeds margins or has self-intersection, shrink each cycle.
    """
    a = float(np.linalg.norm(vec))
    if a < 1.0e-12:
        return None, 0
    amp = min(1.0, max(0.075, np.sqrt(a / (4.0 * D2R))))
    A, K = directions(inv, amp)
    lo, hi = inv.rig.range
    direction = vec / a
    # Pick the initial step from the linearized map, then check the nonlinear
    # solution. Integer repetition is exact for one common rotation vector.
    nominal = min(11.0 * D2R, 0.93 / np.max(abs(K @ direction) / (30 * D2R)))
    repeats = max(1, int(np.ceil(a / nominal)))
    for _ in range(16):
        part = vec / repeats
        increment = Rotation.from_rotvec(part)

        def error(x, n=48, increment=increment):
            return (increment.inv() * effect(inv, [A, K @ x], n)).as_rotvec()

        sol = root(error, part, options=dict(xtol=1.0e-9))
        x = sol.x
        if np.linalg.norm(sol.fun) < 1.0e-6:
            e = error(x, 240)
            J = np.stack([(error(x + d) - sol.fun) / 1.0e-5 for d in np.eye(3) * 1.0e-5], axis=1)
            for _ in range(3):
                if np.linalg.norm(e) < 5.0e-11:
                    break
                x -= np.linalg.solve(J, e)
                e = error(x, 240)
            keys = np.stack([A, K @ x])
            q = trajectory(inv.q0, keys, np.linspace(0, 1, 241))[0]
            margin = (np.minimum(q - lo, hi - q) / (hi - lo)).min()
            if margin >= 0.10 and np.linalg.norm(e) < 5.0e-9 and audit(inv.rig.key, q, False)["passed"]:
                return Stroke(inv.rig, inv.conn, keys, increment), repeats
        repeats += max(1, int(0.1 * repeats))
    raise ArithmeticError("Could not certify a closed AMBAC cycle")


class Turn:
    """Orient to an arbitrary SO(3) goal, starting and ending at rest."""

    def __init__(
        self, rig, goal, *, start=None, reset=False, inv=None, cycle=None, turn_loss=None, follow=()
    ):
        # The retired residual network was fitted on different inertias.
        # Start with the installed mass matrix and solve the actual task.
        inv = Inverse(rig, learned=False) if inv is None else inv
        self.goal = goal
        self.start = R = Rotation.identity() if start is None else start
        rv = (R.inv() * goal).as_rotvec()
        magnitude = np.linalg.norm(rv / SCALE)
        tail = rv * 0.0 if reset or magnitude < 1.0e-10 else rv / max(1.0, magnitude)
        if cycle is not None:
            from .cycle import optimized

            if turn_loss is not None:
                raise ValueError("A specified cycle cannot be combined with automatic turn search")
            loop, self.count = optimized(inv, rv - tail, **cycle)
        else:
            loop, self.count = closed(inv, rv - tail)
        self.strokes = []
        self.info = {}
        finish = None
        if np.linalg.norm(tail) > 1.0e-10:
            x, m = inv.solve(tail, method="learned" if inv.net is not None else "sqp")
            self.info["inverse"] = m
            finish = Stroke(rig, inv.conn, x, Rotation.from_rotvec(tail))
        if turn_loss is not None:
            from .turn_search import choose

            loop, self.count, finish, search = choose(inv, rv, loop, self.count, finish, turn_loss)
            self.info["search"] = search
            tail = finish.goal.as_rotvec() if finish else np.zeros(3)
            if finish and len(finish.keys) == 3:
                self.info.pop("inverse", None)
        self.info.update(
            {
                "closed_cycles": self.count,
                "closed_deg": float(np.linalg.norm(rv - tail) / D2R),
                "open_deg": float(np.linalg.norm(tail) / D2R),
                "goal_wxyz": goal.as_quat(scalar_first=True).tolist(),
            }
        )
        if cycle is not None:
            self.info["optimization"] = loop.optimization
        for _ in range(self.count):
            seg = copy.copy(loop)
            seg.start = R
            R = R * seg.goal
            self.strokes.append(seg)
        if finish is not None:
            finish.start = R
            self.strokes.append(finish)
        if not self.strokes:
            self.strokes = [Stroke(rig, inv.conn, np.zeros(20), Rotation.identity(), start=R)]
        self.idle = []
        for target in follow:
            self.extend(rig, target, reset=reset, loss=turn_loss)
        self.ends = np.cumsum([x.T for x in self.strokes])
        self.T = float(self.ends[-1])
        self.gates = np.r_[0.0, self.ends / self.T]
        self.info["durations"] = [x.T for x in self.strokes]

    def extend(self, rig, target, *, reset, loss):
        """Schedule another target without resetting the state of the free body."""
        from .flight import HOLD

        last = self.strokes[-1]
        q0 = last.sample([last.T], last.T).q[0]
        start = sum(s.T for s in self.strokes)
        inv = Inverse(rig, learned=False, q0=q0)
        pause = Stroke(rig, inv.conn, np.zeros(20), Rotation.identity(), start=self.goal, q0=q0)
        pause.T = HOLD
        self.idle.append((start, start + HOLD))
        self.strokes.append(pause)
        relative = self.goal.inv() * target
        result = dict(
            goal_wxyz=target.as_quat(scalar_first=True).tolist(),
            start_s=start + HOLD,
            angle_deg=float(relative.magnitude() / D2R),
        )
        if reset:
            other = Turn(rig, target, start=self.goal, reset=True, turn_loss=loss)
            self.strokes.extend(other.strokes)
            self.count += other.count
            result.update(method="closed", closed_cycles=other.count, duration_s=other.T)
        else:
            vec = relative.as_rotvec()
            try:
                initial, _ = inv.optimize(vec, n=10)
                x, info = inv.correct(vec, initial, n=64)
                q = trajectory(q0, [x], np.linspace(0.0, 1.0, 241))[0]
                if not audit(rig.key, q, False)["passed"]:
                    raise ValueError("Link interference")
            except (ValueError, ArithmeticError) as e:
                raise ValueError("当前末姿无法直接接到下一目标。请缩小相邻转角或要求每段复位。") from e
            stroke = Stroke(rig, inv.conn, x, relative, start=self.goal, q0=q0)
            if loss is not None:
                from .turn_search import choose

                _, _, stroke, result["search"] = choose(inv, vec, None, 0, stroke, loss)
            self.strokes.append(stroke)
            result.update(method="local_sqp", inverse=info, duration_s=stroke.T)
        self.goal = target
        self.info.setdefault("follow", []).append(result)
        self.info["final_goal_wxyz"] = result["goal_wxyz"]

    def sample(self, t, T):
        if not np.isclose(T, self.T):
            raise ValueError("Use the certified clock")
        t = np.atleast_1d(t)
        at = np.searchsorted(self.ends[:-1], t, side="right")
        p = np.zeros((len(t), 3))
        q = np.zeros((len(t), 20))
        result = Ref(
            p, p.copy(), p.copy(), Rotation.identity(len(t)), p.copy(), p.copy(), q, q.copy(), q.copy()
        )
        for j, seg in enumerate(self.strokes):
            mask = at == j
            if not mask.any():
                continue
            values = seg.sample(t[mask] - (self.ends[j - 1] if j else 0.0), seg.T)
            for k in vars(result):
                getattr(result, k)[mask] = getattr(values, k)
        if (t >= T).any():
            result.R[t >= T] = self.goal
        return result


class Arrival:
    """Route, settling, then an unpowered reorientation. One forward rollout."""

    def __init__(self, rig, timed, goal, *, reset=False, settle=3.0, turn_loss=None, follow=()):
        self.timed = timed
        self.route_s = timed.seconds()
        self.jet_cut = self.route_s + settle
        end = timed.sample([self.route_s], self.route_s)[0]
        if not np.allclose(end.q, ready(rig.key), atol=1.0e-8):
            raise ValueError("Require the installed ready pose")
        self.turn = Turn(rig, goal, start=end.R, reset=reset, turn_loss=turn_loss, follow=follow)
        self.idle = [(self.jet_cut + a, self.jet_cut + b) for a, b in self.turn.idle]
        self.T = self.jet_cut + self.turn.T
        self.gates = (
            np.r_[timed.gates * self.route_s, self.jet_cut, self.jet_cut + self.turn.ends] / self.T
        )

    def sample(self, t, T):
        if not np.isclose(T, self.T):
            raise ValueError("Use the certified clock")
        t = np.atleast_1d(t)
        r = self.timed.sample(t, self.route_s)
        mask = t >= self.jet_cut
        if mask.any():
            a = self.turn.sample(t[mask] - self.jet_cut, self.turn.T)
            for name in ["q", "dq", "ddq", "R", "w", "alpha"]:
                getattr(r, name)[mask] = getattr(a, name)
        return r
