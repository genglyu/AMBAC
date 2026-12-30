"""Direct collocation on a shared clock, with a fuel objective and cyclic posture."""

import casadi as ca
import numpy as np

from ...common import G0
from ...flight import PERIOD
from ...ms_comparison import scenario
from ..coupled.correct import factors
from ..coupled.search import box
from ..coupled.transcribe import Proposal, collocation, curve, profile
from .dynamics import reduced
from .plant import HORIZON, TICKS


def bounded(op, y, lower, upper):
    op.subject_to(op.bounded(ca.vec(lower), ca.vec(y), ca.vec(upper)))


def setup(a, *, locked, debug=False, zero=False, enforce=False):
    """Build once per hardware, branch and grid. No cross-request warm starts."""
    r, n, ids = a.rig, a.n, a.ids
    N, m = len(TICKS), len(ids)
    dt = TICKS * PERIOD
    w = a.window if not locked else 0
    op = ca.Opti()
    target = op.parameter(3)
    f = reduced(a, locked)
    if enforce:
        from ..coupled.dynamics import body

        # Isotropic rotors have no phase-dependent inertia. Their relative
        # acceleration is one term in the motor torque, not its totality.
        dyn = body(r, ids)
        sx = ca.SX.sym("state", 7)
        sq = ca.SX.sym("joints", n)
        sv = ca.SX.sym("rates", n + 3)
        sa = ca.SX.sym("accel", n + 3)
        su = ca.SX.sym("force", m)
        mat = r.at(a.start).B[:, ids]
        omega = f(sx, sq, sv, mat[3:] @ su)[1]
        torques = dyn(ca.vertcat(sq, ca.SX.zeros(3)), sv, sa, omega, su)[2]
        monitor = ca.Function("effort", [sx, sq, sv, sa, su], [torques])
    x = ca.horzcat([1.0] + [0.0] * 6, op.variable(7, N))
    op.subject_to(x[1:4, -1] == target)
    if not zero:
        op.subject_to(x[4:, -1] == 0)
    op.subject_to(x[0, 1:].T >= 0.6)
    B = r.at(a.start).B[:, ids]
    cost = 0
    mask = None
    if zero:
        force = ca.DM.zeros(m, N)
        moment = ca.DM.zeros(3, N)
    else:
        cap = r.caps[ids]
        mask = op.parameter(m, N)
        level = op.variable(m, N)
        bounded(op, level, 0, mask)
        force = ca.repmat(cap, 1, N) * level
        op.subject_to(B[:3] @ force / r.bank == 0)
        op.subject_to((ca.sum1(force) / (scenario(a.name)[2] * G0)).T <= 0.975)
        op.subject_to((r.aux[ids][None, :].astype(float) @ force / r.bank).T <= 0.975)
        moment = B[3:] @ force
        cost += (ca.sum1(force) @ dt) / (0.6 * a.scale.mean())
    movable = np.r_[np.full(n, not locked), np.full(3, a.fraction > 0)]
    nfree = int(sum(movable))
    embed = np.eye(n + 3)[:, movable]
    first = a.start[:n]
    ac, vel = ca.MX.zeros(n + 3, N + 1), ca.MX.zeros(n + 3, N + 1)
    q = ca.repmat(ca.DM(first), 1, N + 1)
    radius = normals = offsets = None
    if nfree:

        def knots(dim, begin, end):
            return ca.horzcat(
                ca.MX.zeros(dim, begin), op.variable(dim, N + 1 - begin - end), ca.MX.zeros(dim, end)
            )

        variables = []
        speeds = []
        if not locked:
            q = ca.repmat(ca.DM(first), 1, N + 1) + knots(n, w + 1, w + 1)
            variables.append(knots(n, w + 1, w + 1))
            speeds.append(knots(n, w + 1, w + 1))
            radius = op.parameter()
            normals = op.parameter(4 * n, N)
            offsets = op.parameter(4, N)
            lo, hi = box(a.name, a.original, 1, local=True)
            gap = np.diff(a.original.range, axis=0)[0] * 0.022
            lo = np.maximum(lo[:, 0], a.original.range[0] + gap)
            hi = np.minimum(hi[:, 0], a.original.range[1] - gap)
            low = ca.repmat(ca.DM(lo - first), 1, N) * radius
            high = ca.repmat(ca.DM(hi - first), 1, N) * radius
        if a.fraction:
            variables.append(knots(3, 1, 1))
            speeds.append(knots(3, 1, 1))
        scale = ca.repmat(r.speed[movable], 1, N + 1)
        vhat = ca.vertcat(*speeds)
        ahat = ca.vertcat(*variables)
        ac = embed @ (scale * ahat)
        vel = embed @ (scale * vhat)
        Q, V, _ = curve(
            ca.vertcat(q[:, :-1], ca.MX.zeros(3, N)),
            vel[:, :-1],
            ac[:, :-1],
            ac[:, 1:],
            ca.repmat(dt[None, :], n + 3, 1),
            1,
        )
        if not locked:
            op.subject_to(Q[:n, w : N - w] == q[:, w + 1 : N - w + 1])
        # One equation per active speed and physical interval.
        if not locked:
            op.subject_to(
                (V[:n, w : N - w] - vel[:n, w + 1 : N - w + 1]) / ca.repmat(r.speed[:n], 1, N - 2 * w)
                == 0
            )
        if a.fraction:
            op.subject_to((V[-3:, :] - vel[-3:, 1:]) / ca.repmat(r.speed[-3:], 1, N) == 0)
            bounded(op, ahat[-3:, :], -0.30, 0.30)
        bounded(op, vhat, -0.932, 0.932)
        cost += 0.0006 * (ca.sumsqr(ahat) + ca.sumsqr(vhat)) / N
    col, b = collocation(3)
    der = []
    y = [op.variable(7, N) for _ in col]
    samples = list(zip(list(col) + [1.0], y + [x[:, 1:]], strict=True))
    if enforce:
        samples.append((0.0, x[:, :-1]))
    for s, z in samples:
        Q, V, A = curve(
            ca.vertcat(q[:, :-1], ca.MX.zeros(3, N)),
            vel[:, :-1],
            ac[:, :-1],
            ac[:, 1:],
            ca.repmat(dt[None, :], n + 3, 1),
            s,
        )
        if enforce:
            tau = monitor(z, Q[:n, :], V, A, force)
            bounded(op, tau / ca.repmat(r.effort, 1, N), -0.945, 0.945)
        if s == 0.0:
            continue
        if not locked:
            p = Q[:n, :]
            # Exclude identically fixed pieces from Opti constraints.
            shift = p - ca.repmat(first, 1, N)
            bounded(op, shift[:, w : N - w], low[:, w : N - w], high[:, w : N - w])
            for i in range(4):
                cut = ca.sum1(normals[i * n : (i + 1) * n, :] * p) - offsets[i, :]
                op.subject_to(cut[:, w : N - w].T >= 0)
        if s < 1:
            if nfree:
                bounded(op, (embed.T @ V) / ca.repmat(r.speed[movable], 1, N), -0.932, 0.932)
            der.append(f(z, Q[:n, :], V, moment)[0])
    for i, z in enumerate(y + [x[:, 1:]]):
        op.subject_to(
            z == x[:, :-1] + ca.repmat(dt[None, :], 7, 1) * sum(b[j, i] * d for j, d in enumerate(der))
        )
    op.minimize(cost)
    op.solver(
        "ipopt",
        {
            "print_time": debug,
            "ipopt": {
                "print_level": 5 if debug else 0,
                "sb": "yes",
                "max_iter": 220,
                "tol": 3e-7,
                "acceptable_tol": 5e-6,
                "acceptable_iter": 4,
                "constr_viol_tol": 1e-9,
                "acceptable_constr_viol_tol": 1e-8,
                "bound_relax_factor": 1e-11,
                "mu_strategy": "adaptive",
                "max_cpu_time": 200.0 if enforce else 90.0,
            },
        },
    )

    def solve(goal, *, warm=None, limits=None, walls=None, amplitude=1.0):
        rot = goal.as_quat(scalar_first=True)
        if rot[0] < 0:
            rot = -rot
        op.set_value(target, rot[1:])
        if radius is not None:
            op.set_value(radius, amplitude)
            if walls is None:
                op.set_value(normals, np.zeros((n * 4, N)))
                op.set_value(offsets, -np.ones((4, N)))
            else:
                normal, off = walls.cuts()
                op.set_value(normals, normal)
                op.set_value(offsets, off)
        if not zero:
            caps = np.full((m, N), 0.975)
            if w:
                caps[:, w:-w] = 0
            if limits is not None:
                caps = np.minimum(caps, limits)
            op.set_value(mask, caps)
        op.set_initial(op.x, np.zeros(op.nx))
        time = np.r_[0, np.cumsum(dt)]
        for s, z in zip(list(col) + [1.0], y + [x[:, 1:]], strict=True):
            t = profile((time[:-1] + s * dt) / HORIZON)
            seed = rot[:, None] * t
            seed[0] += 1 - t
            seed /= np.linalg.norm(seed, axis=0)
            op.set_initial(z[:4, :], seed)
        if warm is not None:
            if not zero:
                op.set_initial(level, np.minimum(warm.force / cap[:, None], caps))
            if nfree:
                if not locked:
                    op.set_initial(q[:, w + 1 : N - w], warm.joints[:n, w + 1 : N - w])
                    op.set_initial(
                        variables[0][:, w + 1 : N - w], warm.accel[:n, w + 1 : N - w] / r.speed[:n, None]
                    )
                    op.set_initial(
                        speeds[0][:, w + 1 : N - w], warm.rates[:n, w + 1 : N - w] / r.speed[:n, None]
                    )
                if a.fraction:
                    op.set_initial(variables[-1][:, 1:-1], warm.accel[-3:, 1:-1] / r.speed[-3:, None])
                    op.set_initial(speeds[-1][:, 1:-1], warm.rates[-3:, 1:-1] / r.speed[-3:, None])
        try:
            sol = op.solve()
        except RuntimeError as exc:
            raise ArithmeticError("Collocation " + op.return_status()) from exc
        acc = np.array(sol.value(ac)) if nfree else np.zeros((n + 3, N + 1))
        thrust = np.array(sol.value(force)) if not zero else np.zeros((m, N))
        C, V, _ = factors(dt)
        return Proposal(
            a.start[:, None] + acc @ C.T,
            acc @ V.T,
            acc,
            np.column_stack(
                [np.r_[1.0, np.zeros(12)], np.vstack([sol.value(x[:4, 1:]), np.zeros((9, N))])]
            ),
            np.maximum(thrust, 0.0),
            dt,
        ), sol.stats()["iter_count"]

    return solve
