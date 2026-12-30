"""Optional bottleneck-speed search for long two-arm AMBAC paths.

Local angular reaction and the derivative of the endpoint on SO(3) are
analytic. The inherited correction, retiming and flight checks are independent.
"""

import shutil
import subprocess
import tempfile
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import casadi as ca
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from ...steering import hat, right_jacobian
from ..authority import DIRECTIONS
from ..ms_ambac import initial
from ..ms_trim import FLIGHT
from .spline import SETTINGS, Search
from .spline_clock import grid


def system(m):
    n = m.nu
    if not (
        m.nv == n + 6
        and m.nbody == n + 2
        and (m.jnt_type[1:] == 3).all()
        and np.all(m.jnt_bodyid == np.arange(1, n + 2))
    ) or any(np.any(x) for x in (m.qpos0[7:], m.dof_armature, m.jnt_pos, m.body_quat[:, 1:])):
        raise ValueError("Expected a tree of hinges with unshifted local joint frames")
    q = ca.SX.sym("q", n)
    v = ca.SX.sym("v", n)
    # local frame root and six serial revolutes
    inertial = []
    pose = {1: (ca.SX.zeros(3), ca.SX.eye(3), ca.SX.zeros(3, n))}
    for i in range(1, m.nbody):
        if i > 1:
            pos, rot, g = pose[m.body_parentid[i]]
            j = i - 2
            x = ca.DM(m.jnt_axis[i - 1])
            u = ca.skew(x)
            r = ca.SX.eye(3) + ca.sin(q[j]) * u + (1 - ca.cos(q[j])) * (u @ u)
            g = ca.SX(g)
            g[:, j] = rot @ x
            pose[i] = pos + rot @ m.body_pos[i], rot @ r, g
        p, r, g = pose[i]
        b = p + r @ m.body_ipos[i]
        h = r @ Rotation.from_quat(m.body_iquat[i], scalar_first=True).as_matrix()
        J = h @ ca.diag(ca.DM(m.body_inertia[i])) @ h.T
        inertial.append((m.body_mass[i], b, J, g))
    c = sum(x * r for x, r, _, _ in inertial) / m.body_mass.sum()
    I = ca.SX.zeros(3, 3)
    K = ca.SX.zeros(3, n)
    for mass, p, J, g in inertial:
        u = ca.skew(p - c)
        vj = ca.jacobian(p - c, q)
        I += J - mass * (u @ u)
        K += J @ g + mass * u @ vj
    A = -ca.inv(I) @ K
    return q, v, A


def reaction(m):
    q, v, A = system(m)
    w = A @ v
    return ca.Function("shape", [q, v], [w, ca.jacobian(w, q), A])


def measure(fun, q, v):
    n = len(q)
    w, j, a = fun(q.T, v.T)
    return (
        np.asarray(w).T,
        np.asarray(j).T.reshape(n, -1, 3).transpose(0, 2, 1),
        np.asarray(a).T.reshape(n, -1, 3).transpose(0, 2, 1),
    )


def endpoint(fun, q0, b, x, goal):
    """Log residual and derivative of the same two-panel Magnus steps as the solver."""
    if len(b[0]) % 2 != 1 or len(b[0]) < 3:
        raise ValueError("An even number of integration panels is needed")
    q = q0 + b[0] @ x
    v = b[1] @ x
    w, j, k = measure(fun, q, v)
    step = 2 / (len(q) - 1)
    a, u, c = w[:-1:2], w[1::2], w[2::2]
    r = (a + 4 * u + c) * (step / 6) + np.cross(a, c) * step**2 / 12
    increments = Rotation.from_rotvec(r).as_matrix()
    after = np.eye(3)
    trans = np.empty_like(increments)
    for i in range(len(increments) - 1, -1, -1):
        trans[i] = after.T
        after = increments[i] @ after
    e = (goal.inv() * Rotation.from_matrix(after)).as_rotvec()
    p = np.linalg.inv(right_jacobian(e)) @ trans @ right_jacobian(r)
    grad = np.zeros((len(q), 3, 3))
    grad[:-1:2] += p * (step / 6) - p @ hat(c) * (step**2 / 12)
    grad[1::2] = p * (step * 2 / 3)
    grad[2::2] += p * (step / 6) + p @ hat(a) * (step**2 / 12)
    m = grad @ j
    l = grad @ k
    jac = (b[0].T @ m.reshape(len(q), -1) + b[1].T @ l.reshape(len(q), -1)).reshape(len(x), 3, -1)
    return e, jac.transpose(1, 0, 2).reshape(3, -1)


@lru_cache(maxsize=4)
def kernel(key, native=True):
    """Only compile local, generated code in a fresh private temporary directory."""
    if key not in ("oggo", "zeong"):
        raise ValueError("No registered dynamics")
    _, r, _, _ = initial(key + FLIGHT[key][0])
    fun = reaction(r.m)
    cc = shutil.which("cc") if native else None
    if not cc:
        return fun
    with tempfile.TemporaryDirectory(prefix="ambac-reaction-") as folder:
        dest = Path(folder) / "reaction.so"
        gen = ca.CodeGenerator("reaction.c", {"with_header": False})
        gen.add(fun)
        src = gen.generate(str(Path(folder).resolve()) + "/")
        subprocess.run(
            [
                cc,
                "-O3",
                "-march=native",
                "-fno-fast-math",
                "-fPIC",
                "-shared",
                src,
                "-lm",
                "-o",
                str(dest),
            ],
            check=True,
        )
        return ca.external("shape", str(dest.resolve()))


def refit(old, knots):
    """Lift the shape into a higher-dimensional basis by dense least squares."""
    if not 1 <= len(old) <= knots <= 84:
        raise ValueError("Unexpected knot count")
    n = knots * 12
    s = grid(len(old), n)[0] @ old
    return np.linalg.lstsq(grid(knots, n)[0], s, rcond=None)[0]


def cost(x, b, rates, order, reg, T):
    speed = b[1] @ x / rates
    accel = b[2] @ x / rates
    n = len(speed) - 1
    # Smooth squared p-norm, independent across phase samples
    mag = np.sum(speed**order, axis=1) + 0.001
    der = speed ** (order - 1) * mag[:, None] ** (2 / order - 1)
    value = 0.5 * (np.sum(mag ** (2 / order)) + reg * np.sum(accel * accel)) / (n * T * T)
    jac = (b[1].T @ der + reg * b[2].T @ accel) / (n * T * T * rates)
    return value, jac


class Repath(Search):
    def __init__(self, k, axis, shape, *, field=None, native=True):
        if k not in ("oggo", "zeong") or not 0 <= axis < 26:
            raise ValueError("Only the two registered arm systems")
        if shape.ndim != 2 or shape.shape[1] != 6 or not np.isfinite(shape).all():
            raise ValueError("Need finite two-arm offsets")
        name = k + FLIGHT[k][0]
        _, r, _, inv = initial(name)
        target = Rotation.from_rotvec(DIRECTIONS[axis] * np.pi / 6)
        recipe = replace(SETTINGS[name], knots=len(shape))
        super().__init__(inv, target, recipe, field)
        self.f = kernel(k, native).map(len(self.base[0]))
        self.x = shape
        self.tref = float(np.mean(np.max(abs(self.base[1] @ shape / r.speed), axis=1)))
        if self.tref <= 0:
            raise ValueError("Need a nonconstant initial path")
        self.region()

    def region(self):
        inv, k = self.inv, self.key
        r = inv.rig
        low, hi = r.range
        lower = low + 0.012 * self.span - inv.q0
        upper = hi - 0.012 * self.span - inv.q0
        if k == "zeong":
            lower = np.maximum(lower, np.deg2rad([-20, -26, -42] * 2))
            upper = np.minimum(upper, np.deg2rad([107, 4.9, 23] * 2))
        else:
            lower[::3] = np.deg2rad(-8.58)
            upper[::3] = np.deg2rad(8.58)
        self.lo = lower
        self.hi = upper
        self.bounds = list(zip(self.lo, self.hi, strict=True)) * self.n

    def propose(self, *, order=8, reg=1e-5, sharp=1, guard=0.023, rounds=4):
        if order not in (8, 20) or reg <= 0 or sharp <= 0 or guard < 0 or not 1 <= rounds <= 8:
            raise ValueError("Invalid continuation schedule")
        x = np.clip(self.x, self.lo, self.hi)
        beta = np.zeros(3)
        guide = self.basis(self.n * 12)[0]
        costbase = self.basis(self.n * 10)
        record = []
        for it in range(rounds):
            weight = sharp * [65, 140, 720, 3100, 12000, 30000][min(it, 5)]
            penalty = [2, 11, 50, 80, 90, 90][min(it, 5)]

            def fn(flat, penalty=penalty, beta=beta, weight=weight):
                y = flat.reshape(-1, self.d)
                e, j = endpoint(self.f, self.inv.q0, self.base, y, self.goal)
                val, jac = cost(y, costbase, self.inv.rig.speed, order, reg, self.tref)
                if self.field:
                    v, g = self.field.penalty(y, guide, guard)
                    val += penalty * v
                    jac += penalty * g
                return val + (beta + 0.5 * weight * e) @ e, jac.ravel() + (beta + weight * e) @ j

            r = minimize(
                fn,
                x.ravel(),
                method="L-BFGS-B",
                jac=True,
                bounds=self.bounds,
                options=dict(maxiter=180 if not it else 115, ftol=5e-12, maxcor=32, gtol=1e-8),
            )
            x = r.x.reshape(-1, self.d)
            e, j = endpoint(self.f, self.inv.q0, self.base, x, self.goal)
            beta = beta + weight * e
            v = costbase[1] @ x / self.inv.rig.speed
            ts = np.linalg.norm(v, axis=1, ord=np.inf)
            row = dict(
                it=it,
                objective=float(r.fun),
                err=float(np.linalg.norm(e)),
                proxy_s=float(np.mean(ts)),
                ratio=float(max(ts) / np.mean(ts)),
                loops=r.nit,
            )
            record.append(row)
        self.record = record
        self.guess = x
        return self.corrected(x)
