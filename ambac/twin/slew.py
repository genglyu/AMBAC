"""Pure AMBAC at zero initial momentum, independent of the thruster layout.

The learned inverse proposes an open stroke. Only the verified solution enters
the motor controller. Translation and angular speed are never imposed on the
base. A separate closed stroke can be repeated for large rotations.
"""

from functools import lru_cache
from time import perf_counter

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from ..spatial import Arc, Connection, integrate
from ..steering import differential, right_jacobian
from .common import D2R
from .path import Ref, ready
from .strategy import DIR, Network

SCALE = D2R * np.array([9.0, 22.0, 28.0])
CAP = D2R * np.array([60.0, 34.0, 38.0, 46.0] * 2 + [50.0, 29.0, 33.0, 44.0, 18.0, 28.0] * 2)
TARGET = DIR / "slew.npz"


def step(s):
    return np.array(
        [s**3 * (10 + s * (-15 + 6 * s)), 30 * s * s * (1 - s) ** 2, 60 * s * (1 - s) * (1 - 2 * s)]
    )


@lru_cache(maxsize=20)
def segment(n):
    u = np.linspace(0, 1, n + 1)[:, None]
    return u, np.ones_like(u)


def omega(conn, q, dq):
    I, L = conn.momentum(q, dq)
    return np.linalg.solve(I, -L[..., None])[..., 0]


def rotation_field(conn, x, n=28, q0=None):
    u, du = segment(n)
    return integrate(omega(conn, (ready() if q0 is None else q0) + u * x, du * x))


class Inverse:
    def __init__(self, rig, *, learned=True, q0=None, cap=CAP):
        self.rig = rig
        self.conn = Connection(rig.m)
        if learned and (q0 is not None or cap is not CAP):
            raise ValueError("The learned inverse starts from the ready posture")
        self.q0 = ready(rig.key) if q0 is None else np.asarray(q0).copy()
        lo, hi = rig.range
        self.lo = np.maximum(-cap, lo + 0.12 * (hi - lo) - self.q0)
        self.hi = np.minimum(cap, hi - 0.12 * (hi - lo) - self.q0)
        if q0 is not None:
            # The previous endpoint may already be in the 10-12% margin.
            # Permit no motion on an axis there, but no further excursion.
            self.lo = np.minimum(0.0, self.lo)
            self.hi = np.maximum(0.0, self.hi)
        # Use the mass matrix with all 6 free-base velocities eliminated.
        rig.at(self.q0)
        m = rig.M
        H = m[6:, 6:] - m[6:, :6] @ np.linalg.solve(m[:6, :6], m[:6, 6:])
        self.H = H
        self.L = H / 2.0e5 + np.diag(1.0 / cap**2)
        I = self.conn.matrices(self.q0)
        A = -np.linalg.solve(I[:, :3], I[:, 3:])
        U = np.linalg.solve(self.L, A.T)
        gram = A @ U
        # Missing or immobilised limbs may leave a rank-deficient shape map.
        self.K = U @ (np.linalg.inv(gram) if np.linalg.cond(gram) < 1e11 else np.linalg.pinv(gram))
        self.net = Network(TARGET) if learned else None

    def objective(self, x):
        return 0.5 * x @ self.L @ x

    def optimize(self, vec, n=6):
        """Slow label generator. No trainable parameters, exact task constraints
        on a low-resolution shape grid and a bounded smooth effort surrogate.
        """
        target = Rotation.from_rotvec(vec)
        initial = np.clip(self.K @ vec, self.lo, self.hi)
        u, du = segment(n)
        key = None

        def evaluate(x):
            nonlocal key
            if key is None or not np.array_equal(key[0], x):
                p, d = differential(self.conn, self.q0 + u * x, du * x, np.array([u, du]))
                err = (target.inv() * p).as_rotvec()
                key = x.copy(), err, np.linalg.solve(right_jacobian(err), d)
            return key[1:]

        res = minimize(
            lambda x: (self.objective(x), self.L @ x),
            initial,
            method="SLSQP",
            jac=True,
            bounds=list(zip(self.lo, self.hi, strict=True)),
            constraints=dict(type="eq", fun=lambda x: evaluate(x)[0], jac=lambda x: evaluate(x)[1]),
            options=dict(ftol=1.0e-7, maxiter=60),
        )
        if np.linalg.norm(evaluate(res.x)[0]) > 1.0e-5:
            raise ArithmeticError(f"Task residual {vec / D2R} {res.message}")
        return res.x, res.nit

    def predict(self, vec):
        if self.net is None:
            raise RuntimeError("No inverse model loaded")
        # Learn the nonlinear residual over the analytical first-order solution.
        return self.K @ vec + self.net(0, vec / SCALE)

    def correct(self, vec, initial, n=32):
        """Solve the remaining 3-D residual with a low-rank secant update."""
        target = Rotation.from_rotvec(vec)
        lo, hi = self.rig.range
        lower = lo + 0.10 * (hi - lo) - self.q0
        upper = hi - 0.10 * (hi - lo) - self.q0
        x = np.clip(initial, lower, upper)
        K = self.K.copy()
        last = None
        error0 = None
        for stepno in range(16):
            actual = rotation_field(self.conn, x, n, self.q0)
            e = (target.inv() * actual).as_rotvec()
            error = np.linalg.norm(e)
            if last is None:
                error0 = error
            if error < 5.0e-8:
                return x, dict(before_deg=error0 / D2R, after_deg=error / D2R, evaluations=stepno + 1)
            if last is not None:
                prev, y = last
                delta = e - y
                K += np.outer(x - prev - K @ delta, delta) / max(delta @ delta, 1.0e-18)
            if stepno in (6, 11):
                u, du = segment(8)
                p, G = differential(self.conn, self.q0 + u * x, du * x, np.array([u, du]))
                K = np.linalg.pinv(G)
            last = x, e
            x = np.clip(x - K @ e, lower, upper)
        raise ArithmeticError(f"Residual failed to converge for {vec / D2R}")

    def solve(self, vec, *, method="learned"):
        vec = np.asarray(vec, float)
        if vec.shape != (3,) or not np.isfinite(vec).all() or np.linalg.norm(vec / SCALE) > 1.0 + 1.0e-7:
            raise ValueError("Outside open-stroke ellipsoid. Use one or more closed cycles first.")
        start = perf_counter()
        if method == "learned":
            x = self.predict(vec)
        elif method == "sqp":
            x, _ = self.optimize(vec)
        elif method == "linear":
            x = self.K @ vec
        else:
            raise ValueError(method)
        guess = perf_counter()
        x, info = self.correct(vec, x)
        info.update(
            method=method,
            guess_ms=1000 * (guess - start),
            solve_ms=1000 * (perf_counter() - start),
            objective=self.objective(x),
        )
        return x, info


def trajectory(q0, keys, s):
    """C² shape components. All velocities and accelerations vanish at rest."""
    h = step(s)
    if len(keys) == 1:
        a = h[:, :, None] * keys[0]
    elif len(keys) in (2, 3):
        t = 2 * s - 1
        u = 1.0 - t * t
        g = np.stack([u**3, -12 * t * u**2, -24 * u**2 + 96 * t * t * u])
        b = np.stack([4 * t * g[0], 8 * g[0] + 4 * t * g[1], 16 * g[1] + 4 * t * g[2]])
        a = g[:, :, None] * keys[0] + b[:, :, None] * keys[1]
        if len(keys) == 3:
            # Let a final joint displacement and a loop share one smooth stroke.
            a += h[:, :, None] * keys[2]
    else:
        raise ValueError("Expected one, two or three shape modes")
    a[0] += q0
    return a


def timing(rig, conn, keys, q0=None, n=161, reserve=0.12):
    """Peak torque scales with inverse duration squared. No external forces."""
    if q0 is None:
        q0 = ready(rig.key)
    pos, vel, acc = trajectory(q0, keys, np.linspace(0.0, 1.0, n))
    low, high = rig.range
    if np.min(pos - low) < 0 or np.min(high - pos) < 0:
        raise ValueError("Joint stop")
    arc = Arc(conn, keys, n - 1, trajectory=(pos, vel, acc))
    tau = arc.effort(np.zeros(3))[0]
    bound = max(
        np.max(abs(tau) / rig.effort / (1 - reserve)) ** 0.5,
        np.max(abs(vel) / rig.speed) / (1 - reserve),
    )
    return 0.04 * float(max(1, np.ceil(bound / 0.04)))


def attitude(conn, q0, keys, n=320):
    """Continuous orientation for diagnostics only, never fed to the base."""
    s = np.linspace(0, 1, n * 2 + 1)
    q, v, _ = trajectory(q0, keys, s)
    w = omega(conn, q, v)
    a, b, c = w[:-1:2], w[1::2], w[2::2]
    rv = (a + 4 * b + c) / (6 * n) + np.cross(a, c) / (12 * n * n)
    R = Rotation.from_rotvec(rv).as_matrix()
    A = np.eye(3)
    out = [A]
    for U in R:
        A = A @ U
        out.append(A)
    qt = Rotation.from_matrix(np.array(out)).as_quat()
    qt[1:] *= np.cumprod(np.where((qt[:-1] * qt[1:]).sum(1) < 0, -1.0, 1.0))[:, None]
    return CubicSpline(s[::2], qt), CubicSpline(s[::2], w[::2])


class Stroke:
    """A prescribed internal shape. The target is independent of its result."""

    def __init__(self, rig, conn, keys, goal, *, start=None, q0=None):
        self.key = rig.key
        self.course = None
        self.clock = None
        self.keys = np.asarray(keys).reshape(-1, rig.m.nu)
        self.goal = goal
        self.start = Rotation.identity() if start is None else start
        self.q0 = ready(rig.key) if q0 is None else q0
        self.Q, self.W = attitude(conn, self.q0, self.keys)
        self.T = timing(rig, conn, self.keys, self.q0)
        self.gates = np.linspace(0, 1, 5)

    def sample(self, t, T):
        s = np.clip(np.atleast_1d(t) / T, 0.0, 1.0)
        v = 1.0 / T
        dv = 0.0
        if self.clock is not None:
            v = self.clock(s, 1)[:, None] / T
            dv = self.clock(s, 2)[:, None] / T**2
            s = np.clip(self.clock(s), 0.0, 1.0)
        p = np.zeros((len(s), 3))
        q, dq, ddq = trajectory(self.q0, self.keys, s)
        r = self.start * Rotation.from_quat(self.Q(s))
        r[s >= 1.0] = self.start * self.goal
        return Ref(
            p,
            p.copy(),
            p.copy(),
            r,
            self.W(s) * v,
            self.W(s, 1) * v**2 + self.W(s) * dv,
            q,
            dq * v,
            ddq * v**2 + dq * dv,
        )
