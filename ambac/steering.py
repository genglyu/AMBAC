"""Pure internal steering between balanced propulsion poses.

An orientation task fixes a member of SO(3). A course-change task only
specifies the inertial direction of a body-fixed vector. In the latter
case the roll about that vector is an additional decision variable.
"""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from .constrained import Separation, Shooting
from .continuation import shape_basis
from .guidance import seed
from .mission import Options, Weights
from .origin import LIFT
from .simulate import clearance
from .soles import HOME, LIFT16
from .spatial import ZERO, Arc, integrate, quaternion, rotation

FASTEST = Options(mode="ambac", reset=False, weights=Weights(0.0, 0.0, 1.0))
DRIVES = 20
LIFT12 = np.asarray(LIFT16)[LIFT]


def direction(vector):
    v = np.asarray(vector, float)
    if v.shape != (3,) or not np.isfinite(v).all() or np.linalg.norm(v) < 1e-10:
        raise ValueError("A finite nonzero direction is required")
    return v / np.linalg.norm(v)


def aim(a, b):
    """Shortest rotation taking one unit vector to another, including a U-turn."""
    a, b = direction(a), direction(b)
    cross = np.cross(a, b)
    s, c = np.linalg.norm(cross), a @ b
    if s > 1.0e-12:
        return Rotation.from_rotvec(cross * (np.arctan2(s, c) / s))
    if c > 0.0:
        return Rotation.identity()
    basis = np.eye(3)[np.argmin(abs(a))]
    return Rotation.from_rotvec(np.pi * direction(np.cross(a, basis)))


def shape(q0, keys, n):
    k = np.asarray(keys)
    if k.ndim != 2 or k.shape[1] != len(q0):
        raise ValueError("Expected a matrix with one column per joint")
    path = shape_basis(n, False, len(k)) @ (k - np.asarray(q0))
    path[0] += q0
    return path


def pose(conn, q0, keys, n=640):
    q, v = shape(q0, keys, n)[:2]
    I, L = conn.momentum(q, v)
    return integrate(np.linalg.solve(I, -L[..., None])[..., 0])


def retime(opt, metrics):
    """Work scales as 1/T² at zero angular momentum, power as 1/T³."""
    limits = [0.005, np.sqrt(metrics["torque"] / opt.cap), metrics["rate"] / np.deg2rad(opt.rate)]
    if opt.power_limit:
        limits.append(np.cbrt(metrics["peak_power"] / opt.power_limit))
    return opt.weights.period(metrics, 1.012 * max(limits))


@dataclass
class Path:
    q0: list
    keys: list
    target: list
    roll_rad: float
    axis: list | None
    timing: dict
    gap_m: float
    seed_id: int = 0

    direct = False

    def trajectory(self, n):
        return shape(self.q0, self.keys, n)

    def samples(self, n, t):
        a = shape(self.q0, self.keys, n)
        a[1] /= t
        a[2] /= t * t
        return a

    @property
    def relative(self):
        return rotation(self.target)

    @property
    def end(self):
        return np.array(self.keys[-1])

    def duration(self, opt=FASTEST):
        return retime(opt, self.timing)


class Pivot(Shooting):
    """Bounded internal path with optional prescribed final configuration."""

    def __init__(
        self,
        conn,
        q0,
        goal,
        *,
        finish=None,
        axis=None,
        opt=FASTEST,
        reserve=0.12,
        n=28,
        controls=4,
        margin=0.045,
        locked=(),
    ):
        self.conn = conn
        self.opt = opt
        self.q0 = np.array(q0)
        m = conn.m
        self.dim = m.nu
        self.n = n
        self.controls = controls
        self.goal = goal
        self.axis = direction(axis) if axis is not None else None
        self.finish = np.asarray(finish) if finish is not None else None
        if self.q0.shape != (self.dim,) or (
            self.finish is not None and self.finish.shape != self.q0.shape
        ):
            raise ValueError("Mismatched joint vectors")
        if n < 12 or n % 2 or not 0.0 <= reserve < 0.5 or not 0 < margin < 0.25:
            raise ValueError("Invalid sampling or endpoint settings")
        self.hybrid = self.open = False
        self.cycles = 1
        self.duty = 0.5
        self.last = self.diff_at = None
        self.snapshots = []
        basis = shape_basis(max(92, controls * 22), False, controls)[0]
        self.separation = Separation(
            m, margin=margin, basis=basis, offset=(1.0 - basis.sum(1, keepdims=True)) * self.q0
        )
        low, high = m.jnt_range[1:].T
        for a in (self.q0, self.finish):
            if a is not None and (
                not np.all(np.isfinite(a)) or np.any(a < low - 1.0e-6) or np.any(a > high + 1.0e-6)
            ):
                raise ValueError("Infeasible starting or terminal posture")
        free = np.ones((controls, self.dim), bool)
        if finish is not None:
            free[-1] = False
        if opt.lock_bends:
            free[:, np.asarray(LIFT16)[3::4]] = False
        if len(locked):
            free[:, np.asarray(locked)] = False
        if finish is not None and np.any(abs(self.q0[~free[0]] - self.finish[~free[0]]) > 1e-7):
            raise ValueError("Locked joints cannot change during a transfer")
        self.which = np.flatnonzero(free)
        self.shape_dim = len(self.which)
        self.limits = np.tile(np.stack([low, high], axis=1), (controls, 1))
        self.limits[: -self.dim] += [0.006, -0.006]
        self.limits[-self.dim :] += reserve * (high - low)[:, None] * np.array([1.0, -1.0])
        self.bounds = [tuple(e) for e in self.limits[self.which]]
        if self.axis is not None:
            self.bounds.append((-np.pi, np.pi))
        self.bounds.append((0.001, None))

    def decode(self, x):
        k = np.tile(self.q0, (self.controls, 1))
        if self.finish is not None:
            k[-1] = self.finish
        k.flat[self.which] = x[: self.shape_dim]
        return k, ZERO, 10.0 * x[-1]

    def target(self, x):
        return self.goal if self.axis is None else self.goal * Rotation.from_rotvec(self.axis * x[-2])

    def arc(self, k, n=None):
        n = n or self.n
        return Arc(self.conn, k, n, trajectory=shape(self.q0, k, n))

    def evaluate(self, x):
        if np.array_equal(x, self.last):
            return self.value
        k, moment, period = self.decode(x)
        arc = self.arc(k)
        miss = (self.target(x).inv() * integrate(arc.geometric)).as_rotvec()
        cost, constraints = self.burn(arc, moment, period)
        self.last = x.copy()
        self.value = np.r_[cost, miss, constraints]
        return self.value

    def guess(self, index=0):
        """Seeds combine the learnt motion with the proposed end-posture change."""
        q = self.q0
        end = self.finish if self.finish is not None else q
        s = np.arange(1, self.controls + 1) / self.controls
        k = q + s[:, None] * (end - q)
        if self.dim == DRIVES:
            a = self.goal.as_rotvec()
            if index % 4 == 2:
                a = -a
            pose0 = seed(Rotation.from_rotvec(a))
            if index % 4 == 1:
                pose0[:2] = -pose0[:2]
            p = np.vstack([np.zeros(12), pose0])
            amps = (0.83, 0.73, 0.90, 0.51)[index % 4]
            if self.controls >= 5:
                # A polygonal traversal of the learnt loop with extra control freedom.
                for j in range(12):
                    k[:, LIFT12[j]] += amps * np.interp(s, [0, 0.33, 0.67, 1], p[:, j])
            else:
                k[0, LIFT12] += amps * pose0[0]
                k[-2, LIFT12] += amps * pose0[1]
            rand = np.random.default_rng(4659 + index)
            k[:-1] += rand.normal(0.0, 0.083 if index % 4 != 3 else 0.39, k[:-1].shape)
            k[:-1] = k[:-1] * 0.81 + 0.19 * HOME
        return k

    def initial(self, shape):
        x = shape.ravel()[self.which]
        if self.axis is not None:
            x = np.r_[x, 0.0]
        x = np.clip(x, *np.array(self.bounds[:-1]).T)
        k = self.decode(np.r_[x, 1.0])[0]
        period = retime(self.opt, self.arc(k).measures(ZERO))
        return np.r_[x, max(0.42, period) / 10.0]

    def residual(self, x, n):
        k = self.decode(x)[0]
        return (self.target(x).inv() * pose(self.conn, self.q0, k, n)).as_rotvec()

    def correction(self, x):
        """Re-shoot on the dense grid without moving the prescribed endpoint."""
        x = x.copy()
        lo, hi = np.array(self.bounds[:-1]).T
        eps = 1.0e-5
        for i in range(12):
            err = self.residual(x, 800)
            if np.linalg.norm(err) < 1.0e-10:
                return x
            if np.linalg.norm(err) > 0.19:
                break
            if i in (0, 3, 7):
                value = self.residual(x, 80)
                J = np.array(
                    [(self.residual(x + h, 80) - value) / eps for h in eps * np.eye(len(x))[:-1]]
                ).T
            v = x[:-1]
            update = lsq_linear(
                np.vstack([J, 1e-6 * np.eye(v.size)]),
                np.r_[-err, np.zeros(v.size)],
                bounds=(lo - v, hi - v),
                method="bvls",
            )
            x[:-1] = np.clip(v + update.x, lo, hi)
        raise ValueError("Could not correct the final heading")

    def accept(self, x, seed_id=0):
        x = self.correction(x)
        k = self.decode(x)[0]
        arc = self.arc(k, 800)
        qpos = np.tile(self.conn.m.qpos0, (len(arc.q), 1))
        qpos[:, 7:] = arc.q
        gap = clearance(self.conn.m, qpos, 1)
        if gap < 0.022:
            raise ValueError(f"Insufficient separation {gap:.4g} m")
        metrics = arc.measures(ZERO)
        return Path(
            self.q0.tolist(),
            k.tolist(),
            list(quaternion(self.target(x))),
            float(0 if self.axis is None else x[-2]),
            None if self.axis is None else self.axis.tolist(),
            metrics,
            float(gap),
            seed_id,
        )

    def solve(self, index=0, iterations=78, guess=None):
        attempts = self.optimize(self.guess(index) if guess is None else np.asarray(guess), iterations)
        for x in attempts:
            if np.linalg.norm(self.evaluate(x)[1:4]) > 0.028 or self.gap(x).min() < -0.021:
                continue
            try:
                return self.accept(x, index)
            except ValueError:
                continue
        raise ValueError(
            f"{self.res.message}, uncorrected error {np.linalg.norm(self.evaluate(self.res.x)[1:4]):.4g}, limit {self.gap(self.res.x).min():.3g}"
        )


def steering_pose(rig, q, u):
    force, moment, _ = rig.fields(q, u)
    if np.linalg.norm(moment) > 1.0e-2:
        raise ValueError("The proposed firing geometry is off trim")
    return direction(force)


def hat(a):
    """Matrix of the cross product, with any leading batch shape."""
    return np.cross(a[..., None, :], np.eye(3)).swapaxes(-1, -2)


def right_jacobian(r):
    """SO(3) exponential differential expressed in the terminal body frame."""
    a = hat(r)
    t = np.linalg.norm(r, axis=-1, keepdims=True)[..., None]
    t2 = t * t
    k1 = 0.5 * np.sinc(0.5 * t / np.pi) ** 2
    k2 = np.where(
        t < 1.0e-3,
        1.0 / 6.0 - t2 / 120.0 + t2 * t2 / 5040.0,
        (t - np.sin(t)) / np.maximum(t * t2, 1.0e-10),
    )
    return np.eye(3) - k1 * a + k2 * (a @ a)


def variation(conn, q0, k, n):
    """Value and endpoint body variation for a clamped spline.

    The mechanical connection depends on configuration only. Perturb one
    joint at all collocation nodes, then apply the chain rule to every
    control via the spline basis and its first derivative. Differentiate
    the same Magnus products as in spatial.integrate, including cross terms.
    """
    B = shape_basis(n, False, len(k))
    q, v = shape(q0, k, n)[:2]
    return differential(conn, q, v, B)


def differential(conn, q, v, B):
    n = len(q) - 1
    d = conn.m.nu

    def matrix(q):
        x = conn.matrices(q)
        return np.linalg.solve(x[..., :3], -x[..., 3:])

    Q = matrix(q)
    w = (Q @ v[..., None])[..., 0]
    eps = 2e-6
    dq = np.empty_like(Q)
    for j in range(d):
        perturbed = q.copy()
        perturbed[:, j] += eps
        dq[:, :, j] = ((matrix(perturbed) - Q) @ v[..., None])[..., 0] / eps
    # d(omega)/d(controls), node × rotation component × control coordinate
    dw = (
        dq[:, :, None, :] * B[0, :, None, :, None] + Q[:, :, None, :] * B[1, :, None, :, None]
    ).reshape(n + 1, 3, -1)
    a, b, c = w[:-1:2], w[1::2], w[2::2]
    da, db, dc = dw[:-1:2], dw[1::2], dw[2::2]
    h = 2.0 / n
    r = (a + 4 * b + c) * (h / 6.0) + h * h / 12.0 * np.cross(a, c)
    dr = (da + 4 * db + dc) * (h / 6.0) + h * h / 12.0 * (hat(a) @ dc - hat(c) @ da)
    R = Rotation.from_rotvec(r).as_matrix()
    J = right_jacobian(r) @ dr
    end = np.eye(3)
    grad = np.zeros_like(J[0])
    for j in range(len(r) - 1, -1, -1):
        grad += end.T @ J[j]
        end = R[j] @ end
    return Rotation.from_matrix(end), grad


class Geometric(Pivot):
    """Find a feasible homotopy before spending time on torque optimization."""

    def residual_gradient(self, x, n=None):
        k = self.decode(x)[0]
        actual, J = variation(self.conn, self.q0, k, n or self.n)
        J = J[:, self.which]
        E = self.target(np.r_[x, 1.0]).inv() * actual
        if self.axis is not None:
            J = np.column_stack((J, -E.inv().apply(self.axis)))
        err = E.as_rotvec()
        return err, np.linalg.solve(right_jacobian(err), J)

    def feasible(self, index=0, iterations=60, guess=None, roll=0.0, soft=0.00022):
        from scipy.optimize import minimize

        k = self.guess(index) if guess is None else np.asarray(guess)
        x = self.initial(k)[:-1]
        if self.axis is not None:
            x[-1] = roll
        # A strictly positive path metric regularizes redundant directions.
        B = shape_basis(80, False, self.controls)
        H = (B[1].T @ B[1] + 0.0018 * (B[2].T @ B[2])) / 80.0
        D = (
            np.tile(
                [
                    0.91,
                    1.0,
                    0.95,
                    0.85,
                    1.0,
                    1.0,
                    1.0,
                    0.9,
                    1.55,
                    1.45,
                    1.0,
                    1.28,
                    0.54,
                    0.5,
                    1.5,
                    1.45,
                    1.0,
                    1.28,
                    0.54,
                    0.5,
                ],
                (self.controls, 1),
            )
            if self.dim == 20
            else 1.0
        )

        def path_cost(x):
            delta = self.decode(x)[0] - self.q0
            costate = (H @ delta) * D
            g = costate.ravel()[self.which]
            if self.axis is not None:
                g = np.r_[g, 0.0]
            return 0.5 * np.sum(costate * delta), g

        last = None

        def values(x):
            nonlocal last
            if last is not None and np.array_equal(x, last[0]):
                return last[1:]
            err, J = self.residual_gradient(x)
            f, g = path_cost(x)
            last = (x.copy(), err, J, f, g)
            return last[1:]

        def objective(x):
            err, J, f, g = values(x)
            return 0.5 * (err @ err) + soft * f, err @ J + soft * g

        collision = dict(type="ineq", fun=self.gap, jac=self.gap_jac)
        kwargs = dict(bounds=self.bounds[:-1], jac=True, method="SLSQP")
        res = minimize(
            objective,
            x,
            constraints=[collision],
            options=dict(maxiter=iterations, ftol=3.0e-9),
            **kwargs,
        )
        x = res.x
        a = np.linalg.norm(values(x)[0])
        if a > 0.40 or self.gap(x).min() < -0.34:
            raise ValueError(f"No homotopy, angle={a:.4f}, margin={self.gap(x).min():.3f}")
        eq = dict(type="eq", fun=lambda x: values(x)[0], jac=lambda x: values(x)[1])
        opt = minimize(
            lambda a: (0.01 * values(a)[2], 0.01 * values(a)[3]),
            x,
            constraints=[eq, collision],
            options=dict(maxiter=22, ftol=2.0e-8),
            **kwargs,
        )
        x = opt.x if self.gap(opt.x).min() > -0.28 and np.linalg.norm(values(opt.x)[0]) < 0.13 else x
        # Nearest feasible point on a finer collocation grid. Rebuilding
        # the witnesses separates the heading correction from mesh aliasing.
        nominal = x.copy()
        last = None
        self.n = max(72, self.n)
        dense = shape_basis(800, False, self.controls)[0]
        self.separation = Separation(
            self.conn.m, margin=0.061, basis=dense, offset=(1.0 - dense.sum(1, keepdims=True)) * self.q0
        )
        for _ in range(3):
            result = minimize(
                lambda a, nominal=nominal: (0.5 * np.sum((a - nominal) ** 2), a - nominal),
                x,
                constraints=[eq, collision],
                options=dict(maxiter=25, ftol=1.0e-9),
                **kwargs,
            )
            x = result.x
            if self.gap(x).min() > -0.003 and np.linalg.norm(values(x)[0]) < 0.00025:
                break
            if self.gap(x).min() < -0.30:
                raise ValueError("Heading adjustment crossed an obstacle")
            nominal = x.copy()
        return self.accept(np.r_[x, 1.0], index)
