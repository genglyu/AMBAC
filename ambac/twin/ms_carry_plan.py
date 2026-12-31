"""Whole-course retargeting with asymmetric arm inertia and a world-fixed sight line."""

import time
from dataclasses import replace
from pathlib import Path

import casadi as ca
import numpy as np

from .common import D2R
from .ms_carrier import CASES, loaded
from .ms_course import paces, plan
from .ms_stride import EFFORT, RATE, combined, dynamics, evaluate, regulator, vehicle

OUT = Path("results/motion/armed")
WORK = Path(".local-study/motion/armed")
H = 0.02


def reference(case):
    k = case.key
    p, e = paces(k)
    s = plan(k)
    x, f = combined(p, s["running"], e, s["sprint"], s["hurdle"], s["accelerate"])
    return replace(p, key=case), x, f


def bore(case, q):
    roll, pitch, yaw = [q[i] for i in (3, 4, 5)]

    def rot(i, angle):
        a = ca.skew(np.eye(3)[i])
        return ca.SX.eye(3) + ca.sin(angle) * a + (1 - ca.cos(angle)) * (a @ a)

    arm = ca.mtimes(
        [
            rot(2, yaw),
            rot(1, pitch),
            rot(0, roll),
            rot(1, -q[10]),
            rot(0, -q[11]),
            rot(2, -q[12]),
            rot(1, -q[13]),
        ]
    )
    return arm @ np.array(loaded(case)[1]["axis"])


def local(case):
    x = ca.SX.sym("x", 26, 3)
    f = ca.SX.sym("f", 3, 8)
    q = (x[:, 0] + 4 * x[:, 1] + x[:, 2]) / 6
    v = (x[:, 2] - x[:, 0]) / (2 * H)
    a = (x[:, 2] + x[:, 0] - 2 * x[:, 1]) / H**2
    r, tau, pts, R, com, vel = dynamics(case)(q, v, a, f)
    feet = []
    for side in range(2):
        rot = R[:, 3 * side : 3 * side + 3]
        feet.append(
            ca.vertcat(
                ca.sum2(pts[:, 4 * side : 4 * side + 4]) / 4,
                rot[2, 0],
                rot[2, 1],
                rot[1, 0],
                vel[:, side],
            )
        )
    A = bore(case, q)
    return ca.Function(
        "node",
        [x, f],
        [
            r,
            tau / EFFORT,
            q,
            v[6:] / RATE,
            ca.vertcat(*feet),
            pts[2, :].T,
            pts[1, :].T,
            ca.vertcat(A[:, 0], A[2, 1]),
        ],
    )


def solve(case, initial=None):
    start = time.time()
    p, x0, f0 = reference(case)
    m = vehicle(case)
    ref = evaluate(p, x0, f0, np.arange(len(f0)) * H)
    n = len(f0)
    nlp = ca.Opti()
    # Spline controls span the entire course. Never mirror the loaded side.
    X = nlp.variable(26, n + 2)
    X0 = x0.copy()
    X0[:, 10:14] = np.array(case.neutral) * D2R
    X0[:, 10] += X0[:, 4] - 20 * D2R
    X0[:, 6:10] = (
        np.array([14, 27, -13, 72]) * D2R + 0.15 * (x0[:, 6:10] - np.array([-20, 20, -10, 76]) * D2R)
        if case.shield_kg
        else x0[:, 6:10]
    )
    nlp.set_initial(X, (X0 if initial is None else initial[0]).T)
    # Track the bare legs and pelvis, allow rebalancing in roll and yaw.
    scale = np.r_[
        0.22,
        0.19,
        0.12,
        0.12,
        0.12,
        0.16,
        [0.26, 0.09, 0.13, 0.22] if case.shield_kg else [0.54, 0.14, 0.18, 0.4],
        [0.14, 0.14, 0.15, 0.12] if case.shoulder else [0.38, 0.19, 0.22, 0.34],
        [0.16, 0.12, 0.12, 0.17, 0.14, 0.13] * 2,
    ]
    cost = ca.sumsqr((X - X0.T) / scale)
    error = X - X0.T
    cost += 0.0008 * ca.sumsqr((error[:, :-2] + error[:, 2:] - 2 * error[:, 1:-1]) / H**2)
    cost += 0.000003 * ca.sumsqr((X[:, 3:] - 3 * X[:, 2:-1] + 3 * X[:, 1:-2] - X[:, :-3]) / H**3)
    # Only supported feet can carry a wrench.
    forces = ca.MX.zeros(24, n)
    stance = []
    for j in range(2):
        ix = np.flatnonzero(f0[:, 2, j * 4 : j * 4 + 4].sum(1) > 1e-6)
        if not len(ix):
            continue
        y = nlp.variable(12, len(ix))
        target = f0[ix, :, j * 4 : j * 4 + 4].transpose(0, 2, 1).reshape(-1, 12).T
        nlp.set_initial(
            y,
            target
            if initial is None
            else initial[1][ix, :, j * 4 : j * 4 + 4].transpose(0, 2, 1).reshape(-1, 12).T,
        )
        forces[j * 12 : j * 12 + 12, ix.tolist()] = y
        cost += 1.4 * ca.sumsqr(y - target)
        nlp.subject_to(ca.vec(y[2::3, :]) >= 0)
        for phi in np.arange(8) * np.pi / 4:
            nlp.subject_to(
                ca.vec(np.cos(phi) * y[0::3, :] + np.sin(phi) * y[1::3, :] - 0.54 * y[2::3, :]) <= 0
            )
        boundaries = np.flatnonzero(np.diff(np.r_[False, np.isin(np.arange(n), ix), False])).reshape(
            -1, 2
        )
        edges = np.r_[boundaries[:, 0] - 1, boundaries[:, 1]]
        edges = edges[(edges >= 0) & (edges < n)]
        stance.append((j, np.sort(np.r_[ix, edges]), edges))
    cost += 0.8 * ca.sumsqr(forces[:, 1:] - forces[:, :-1])
    r, tau, q, v, feet, height, lateral, aim = local(case).map(n)(
        X[:, (np.arange(n)[:, None] + np.arange(3)).ravel().tolist()], ca.reshape(forces, 3, 8 * n)
    )
    nlp.subject_to(ca.vec(r) == 0)
    nlp.subject_to(nlp.bounded(-0.934, ca.vec(tau), 0.934))
    nlp.subject_to(nlp.bounded(-0.91, ca.vec(v), 0.91))
    lo = m.jnt_range[1:, 0] + 0.028
    hi = m.jnt_range[1:, 1] - 0.028
    lo[1] = D2R * (21 if case.shield_kg else 17)
    lo[5] = D2R * 18
    lo[[9, 15]] += 0.045
    if case.shoulder:
        lo[7] = (case.neutral[3] - 1) * D2R
        hi[7] = (case.neutral[3] + 1) * D2R
    nlp.subject_to(nlp.bounded(ca.repmat(lo, n, 1), ca.vec(q[6:, :]), ca.repmat(hi, n, 1)))
    cost += (
        0.3 * ca.sumsqr(tau)
        + ca.sumsqr((aim[:3, :] - [1, 0, 0]) / 0.016)
        + ca.sumsqr((aim[3, :] - np.sin(case.tilt * D2R)) / 0.12)
    )
    for j, active, edges in stance:
        a = active.tolist()
        foot = feet[12 * j : 12 * j + 12, :]
        pos = ref["points"][active, j].mean(1).T
        nlp.subject_to(ca.vec(foot[:6, a] - np.vstack((pos, np.zeros_like(pos)))) == 0)
        nlp.subject_to(ca.vec(foot[6:, edges.tolist()]) == 0)
        swing = np.setdiff1d(np.arange(n), active)
        nlp.subject_to(ca.vec((1 - 2 * j) * lateral[4 * j : 4 * j + 4, swing.tolist()]) >= 0.095)
        target = ref["points"][swing, j, :, 2].T
        nlp.subject_to(
            ca.vec(
                height[4 * j : 4 * j + 4, swing.tolist()]
                - np.minimum(target * 0.78, np.maximum(target - 0.12, 0.001))
            )
            >= 0
        )
    nlp.minimize(cost)
    nlp.solver(
        "ipopt",
        {"print_time": True},
        {
            "max_iter": 80,
            "tol": 1.0e-4,
            "acceptable_tol": 0.002,
            "acceptable_constr_viol_tol": 1.0e-5,
            "acceptable_iter": 2,
            "print_level": 5,
            "mu_strategy": "adaptive",
            "sb": "yes",
        },
    )
    print("ready", case, n, time.time() - start, flush=True)
    sol = nlp.solve()
    print("done", time.time() - start, flush=True)
    return sol.value(X).T, sol.value(forces).T.reshape(n, 8, 3).transpose(0, 2, 1)


def prepare(case, x, f, strength=0.35, weight=200):
    p = replace(paces(case.key)[0], key=case)
    ref = evaluate(p, x, f, np.arange(4 * (len(f) - 1) + 1) * 0.005)
    q = ca.SX.sym("q", 26)
    jac = ca.Function("direction", [q], [ca.jacobian(bore(case, q)[:, 0], q)])
    n = len(ref["t"])
    out = np.asarray(jac.map(n)(ref["coord"].T)).reshape(3, n, 26).transpose(1, 0, 2)
    gain = regulator(p, ref, strength=strength, output=weight * out)
    return ref, gain


if __name__ == "__main__":
    import argparse

    from .ms_course import course_record, dump, read_course

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", choices=CASES)
    parser.add_argument("--cold", action="store_true")
    args = parser.parse_args()
    case = CASES[args.name]
    WORK.mkdir(parents=True, exist_ok=True)
    initial = None
    if not args.cold:
        data = read_course(case.name, OUT)
        initial = (np.array(data["x"]), np.array(data["f"]))
    x, f = solve(case, initial)
    dump(
        WORK / (case.name + "-candidate.json"),
        course_record(case.name, dict(x=x.tolist(), f=f.tolist())),
    )
