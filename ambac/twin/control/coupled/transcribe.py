"""Direct transcription on uniform then integer-duration blocks.

Joint accelerations vary linearly. We integrate body motion at Gauss nodes,
holding each valve fixed in its own mounting frame over the block.
"""

from dataclasses import dataclass

import casadi as ca
import numpy as np
from scipy.spatial.transform import Rotation

from .dynamics import body, fdyn


@dataclass
class Proposal:
    joints: np.ndarray
    rates: np.ndarray
    accel: np.ndarray
    nodes: np.ndarray
    force: np.ndarray
    dt: np.ndarray

    @property
    def T(self):
        return float(self.dt.sum())


def collocation(order):
    nodes = (1 + np.polynomial.legendre.leggauss(order)[0]) / 2
    pts = np.r_[nodes, 1.0]
    polys = [
        np.polyint(np.poly1d(np.delete(nodes, i), True) / np.prod(a - np.delete(nodes, i)))
        for i, a in enumerate(nodes)
    ]
    return nodes, np.stack([p(pts) - p(0) for p in polys])


def profile(x):
    return x**3 * (10 + x * (-15 + 6 * x))


def curve(q, v, a, b, dt, s):
    delta = b - a
    return (
        q + s * dt * v + (0.5 * s**2 * a + (s**3 / 6) * delta) * dt**2,
        v + (s * a + 0.5 * s**2 * delta) * dt,
        a + s * delta,
    )


def layout(
    rig,
    check,
    thrust,
    mode,
    N,
    *,
    order=3,
    debug=False,
    power_kw=None,
    relaxed=False,
    seed=None,
    ankle=False,
):
    """Reuse the structure for different axes on the same model, without carrying state."""
    if mode not in ("limbs", "both", "jets") or not 4 <= N <= 40 or order not in (3, 4):
        raise ValueError("Unsupported actuation set or quadrature")
    if power_kw is not None and not 0 < power_kw < np.inf:
        raise ValueError("Invalid power cap")

    free = mode != "jets"
    powered = mode != "limbs"
    epigraph = seed is not None and power_kw is not None
    ids = np.flatnonzero(rig.usable) if powered else np.array([], int)
    n, m = rig.m.nu, len(ids)
    stationary = powered and (not free or (not relaxed and (rig.bodies[ids] == 1).all()))
    translation = 0.018 if relaxed else 0.000045
    bodyfun = body(rig, ids)
    f = fdyn(bodyfun, n, m)
    opti = ca.Opti()
    col, b = collocation(order)
    q0 = check.x.q
    total = opti.variable()
    duration = opti.parameter(1, N)
    dt = total * duration
    opti.subject_to(opti.bounded(0.24, total, 50))
    vcap = rig.speed
    x0 = np.r_[1.0, np.zeros(12)]
    tgoal = opti.parameter(3)
    x = ca.horzcat(x0, opti.variable(13, N))
    opti.subject_to(x[1:4, -1] == tgoal)
    opti.subject_to(x[0, :].T >= 0.6)
    if powered:
        if stationary:
            opti.subject_to(x[4:7, -1] == 0)
        else:
            opti.subject_to(x[4:, -1] == 0)
            opti.subject_to(opti.bounded(-translation, ca.vec(x[7:10, 1:-1]), translation))
    positions = []
    costs = 0.0
    zero = ca.DM.zeros(n)
    if free:
        q = ca.horzcat(q0, opti.variable(n, N))
        v = ca.horzcat(zero, opti.variable(n, N - 1), zero)
        a = ca.horzcat(zero, opti.variable(n, N - 1), zero)
        lo, hi = rig.range
        gap = (hi - lo) * 0.022
        positions.append(q[:, 1:])
        opti.subject_to(opti.bounded(-0.953, ca.vec(v[:, 1:-1] / ca.repmat(vcap, 1, N - 1)), 0.953))
        costs += ca.sumsqr((a[:, 1:] - a[:, :-1]) / ca.repmat(vcap, 1, N)) * total**2 * 1e-5 / (n * N)
    else:
        q = ca.repmat(q0, 1, N + 1)
        v = ca.DM.zeros(n, N + 1)
        a = ca.DM.zeros(n, N + 1)
    if powered:
        throttle = opti.variable(m, N)
        caps = rig.caps[ids]
        zcap = opti.parameter(m, N)
        force = ca.repmat(caps, 1, N) * throttle
        opti.subject_to(opti.bounded(0, ca.vec(throttle), ca.vec(zcap)))
        opti.subject_to((rig.aux[ids][None, :].astype(float) @ force / rig.bank).T <= 0.975)
        opti.subject_to((ca.sum1(force) / thrust).T <= 0.975)
        if stationary:
            matrix = rig.at(q0).B[:3, ids]
            if np.linalg.matrix_rank(matrix) != 3:
                raise ValueError("Expect a complete translation basis")
            opti.subject_to(matrix @ force / rig.bank == 0)
        costs += 0.001 * ca.sum2(ca.sum1(force) * duration) / rig.bank
        costs += 0.0004 * ca.sumsqr(throttle[:, 1:] - throttle[:, :-1]) / (m * N)
    else:
        force = ca.DM.zeros(0, N)
    y = [opti.variable(13, N) for _ in col]
    qs, vs, acc = curve(q[:, :-1], v[:, :-1], a[:, :-1], a[:, 1:], ca.repmat(dt, n, 1), 1.0)
    if free:
        opti.subject_to(qs == q[:, 1:])
        opti.subject_to(vs == v[:, 1:])
    deriv = []
    for s, z in list(zip(col, y, strict=True)) + [(0, x[:, :-1]), (1, x[:, 1:])]:
        qs, vs, acc = curve(q[:, :-1], v[:, :-1], a[:, :-1], a[:, 1:], ca.repmat(dt, n, 1), s)
        rhs, tau = f(z, qs, vs, acc, force)
        opti.subject_to(opti.bounded(-0.95, ca.vec(tau / ca.repmat(rig.effort, 1, N)), 0.95))
        if free and power_kw is not None:
            watts = tau * vs / (1000 * power_kw)
            if epigraph:
                positive = opti.variable(n, N)
                opti.subject_to(ca.vec(positive - watts) >= 0)
                opti.subject_to(ca.vec(positive) >= 0)
                opti.subject_to(ca.sum1(positive).T <= 0.925)
                costs += 1.0e-5 * ca.sum1(ca.sum2(positive))
            else:
                opti.subject_to(ca.sum1(0.5 * (watts + ca.sqrt(watts**2 + 1.0e-10))).T <= 0.92)
        if 0 < s < 1:
            if powered and not stationary:
                opti.subject_to(opti.bounded(-translation, ca.vec(z[7:10, :]), translation))
            deriv.append(rhs)
            if free:
                opti.subject_to(opti.bounded(-0.95, ca.vec(vs / ca.repmat(vcap, 1, N)), 0.95))
                positions.append(qs)
    for i, z in enumerate(y + [x[:, 1:]]):
        opti.subject_to(
            z == x[:, :-1] + ca.repmat(dt, 13, 1) * sum(b[j, i] * d for j, d in enumerate(deriv))
        )
    if free:
        lb = opti.parameter(n, N)
        ub = opti.parameter(n, N)
        opti.set_value(lb, np.repeat((lo + gap)[:, None], N, axis=1))
        opti.set_value(ub, np.repeat((hi - gap)[:, None], N, axis=1))
        for pos in positions:
            opti.subject_to(opti.bounded(ca.vec(lb), ca.vec(pos), ca.vec(ub)))
            if ankle:
                # A local inner region for the calf / foot pair, both sides.
                # Outside it may also be safe. All final trajectories undergo a geometry audit.
                for j in (12, 18):
                    for sign in (-1, 1):
                        expr = pos[j, :] + sign * pos[j + 1, :]
                        limit = np.deg2rad(35)
                        opti.subject_to(opti.bounded(-limit, expr.T, limit))
        walls = 4
        norm = opti.parameter(walls * n, N)
        offset = opti.parameter(walls, N)
        opti.set_value(norm, np.zeros((walls * n, N)))
        opti.set_value(offset, -np.ones((walls, N)))
        for p in positions:
            for l in range(walls):
                opti.subject_to(ca.sum1(norm[l * n : (l + 1) * n, :] * p).T >= offset[l, :].T)
    mint = opti.parameter()
    opti.subject_to(total >= mint)
    opti.minimize(total + costs)
    opti.solver(
        "ipopt",
        {
            "expand": True,
            "print_time": debug,
            "ipopt": {
                "print_level": 5 if debug else 0,
                "max_iter": 190 if epigraph else 120,
                "acceptable_iter": 4,
                "acceptable_dual_inf_tol": 0.001,
                "acceptable_constr_viol_tol": 1e-8,
                "acceptable_obj_change_tol": 1e-6,
                "sb": "yes",
                "tol": 3e-7,
                "acceptable_tol": 1e-5,
                "bound_relax_factor": 1e-10,
                "mu_strategy": "adaptive",
                "hessian_approximation": "limited-memory",
                "limited_memory_max_history": 18,
                "accept_every_trial_step": "no",
            },
        },
    )

    def optimize(goal, Tguess, prev=None, nsteps=None, mask=None, lower=None, upper=None, cuts=None):
        # set_initial stores values on Opti, even after a solve. Never carry a
        # previous task's warm start over a new axis.
        opti.set_initial(opti.x, np.zeros(opti.nx))
        opti.set_value(tgoal, goal.as_quat(scalar_first=True)[1:])
        opti.set_value(mint, 0 if nsteps is None else np.sum(nsteps) * 0.04)
        if free and cuts is not None:
            opti.set_value(norm, cuts[0])
            opti.set_value(offset, cuts[1])
        if free and lower is not None:
            opti.set_value(lb, np.maximum(lower, (lo + gap)[:, None]))
            opti.set_value(ub, np.minimum(upper, (hi - gap)[:, None]))
        opti.set_value(duration, np.ones(N) / N if nsteps is None else nsteps / np.sum(nsteps))
        opti.set_initial(total, Tguess)
        if powered:
            opti.set_initial(throttle, 0.03)
            opti.set_value(zcap, 0.975 * np.ones((m, N)) if mask is None else mask * 0.975)
        if free:
            opti.set_initial(q[:, 1:], np.repeat(q0[:, None], N, axis=1))
        for z, shift in zip(y + [x[:, 1:]], np.r_[col, 1.0], strict=True):
            phi = profile((np.arange(N) + shift) / N)
            opti.set_initial(
                z[:4, :],
                Rotation.from_rotvec(phi[:, None] * goal.as_rotvec()).as_quat(scalar_first=True).T,
            )
        if seed is not None and prev is None:
            if nsteps is None:
                opti.set_value(duration, seed.fractions())
            seed.initialize(
                opti,
                Tguess,
                rig,
                ids,
                q,
                v,
                a,
                throttle if powered else None,
                y + [x[:, 1:]],
                np.r_[col, 1.0],
                free,
            )
        if prev is not None:
            opti.set_initial(opti.x, prev)

        try:
            sol = opti.solve()
        except RuntimeError:
            if not opti.stats()["iter_count"]:
                raise
            sol = opti.debug
            # Keep a failed local solve for diagnostics. Verification is independent.

        def val(k):
            return np.array(sol.value(k) if isinstance(k, ca.MX) else k)

        stats = opti.stats()
        g = np.ravel(val(opti.g))
        error = max(
            0.0, float(np.max(np.ravel(val(opti.lbg)) - g)), float(np.max(g - np.ravel(val(opti.ubg))))
        )
        report = dict(
            status=stats["return_status"],
            steps=stats["iter_count"],
            time_s=float(val(total)),
            residual=error,
        )
        plan = Proposal(
            val(q), val(v), val(a), val(x), val(force) if powered else np.zeros((0, N)), val(dt).ravel()
        )
        return plan, val(opti.x), report

    return optimize, ids, f
