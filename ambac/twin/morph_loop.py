"""Finite-angle geometric phases with repeatable, power-off endpoints."""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from ..spatial import integrate
from ..steering import differential, right_jacobian
from .authority import DIRECTIONS
from .build import write
from .common import D2R
from .cycle import functions
from .flight import flight
from .mobility import table
from .morph_turn import FOLDER, setup
from .morphology import SPECS
from .slew import Stroke, omega, trajectory

SEEDS = (
    [-38.0, 26.0, 32.0],
    [22.0, 22.0, 34.0],
    [-50.0, 30.0, -21.0],
    [-20.0, 25.0, 33.0, 24.0, 13.0, -25.0],
)


def retrace(inv, initial, n=40):
    """A retraced loop has zero phase. Its transverse derivative need not vanish."""
    A = np.resize(initial, inv.rig.m.nu) * D2R
    keys = np.stack([A, A * 0.0])
    b = functions(n, len(keys))
    value, J = differential(inv.conn, inv.q0 + b[0] @ keys, b[1] @ keys, b)
    if value.magnitude() > 1.0e-6:
        raise ArithmeticError("Nonzero reciprocal phase")
    return A, J[:, len(A) :]


def phase(inv, keys, n=400):
    b = functions(n, len(keys))
    return integrate(omega(inv.conn, inv.q0 + b[0] @ keys, b[1] @ keys))


def solve(
    inv,
    vec,
    seed=0,
    finish=False,
    *,
    preserve_start=False,
    near=None,
    radius=0.0,
    corridor=None,
    planes=None,
    warm=None,
):
    """Shape SQP with hard direction and sampled range constraints."""
    modes = 3 if finish else 2
    q0 = inv.q0
    d = len(q0)
    low, high = inv.rig.range
    lo = low + 0.111 * (high - low) - q0
    hi = high - 0.111 * (high - low) - q0
    if inv.rig.key == "ball" and d == 6:
        hi[[0, 3]] = np.deg2rad(78.0) - q0[[0, 3]]
        hi[[2, 5]] = np.deg2rad(98.0) - q0[[2, 5]]
    if inv.rig.key == "zeong" and d == 6:
        lo[[1, 4]] = np.deg2rad(4.0) - q0[[1, 4]]
    if corridor is not None:
        # Absolute shape bounds for routing around a folded arm's hull.
        # A dense independent FCL check is still required after refinement.
        lo = np.maximum(lo, corridor[0] - q0)
        hi = np.minimum(hi, corridor[1] - q0)
    if preserve_start:
        # The calibrated Ball starts at 10% abduction travel. Imposing an
        # 11.1% interior bound on the same starting position is infeasible.
        lo = np.minimum(lo, 0.0)
        hi = np.maximum(hi, 0.0)
    A, J = retrace(inv, SEEDS[seed])
    z = np.clip(inv.K @ vec, lo, hi) if finish else np.zeros(d)
    partial = (
        phase(inv, [np.zeros(d), np.zeros(d), z], 64).inv() * Rotation.from_rotvec(vec)
    ).as_rotvec()
    B = np.linalg.pinv(J) @ partial
    B *= min(1.0, 0.57 / max(1.0e-8, np.max(abs(B))))
    start = np.r_[A, B, z] if finish else np.r_[A, B]
    b = functions(24, modes)
    h = functions(30, modes)
    G = np.kron(h[0, 1:], np.eye(d))
    lb, ub = np.tile(lo, 30), np.tile(hi, 30)
    if near is not None:
        # A local change to the final cycle can free its end while retaining
        # the clearance of an already verified path. Check via FCL afterwards.
        if not finish or radius <= 0:
            raise ValueError("Expected a positive neighborhood of a closed stroke")
        start = np.r_[np.asarray(near).ravel(), np.zeros(d)]
        ref = G @ start
        lb = np.maximum(lb, ref - radius)
        ub = np.minimum(ub, ref + radius)
        if inv.rig.key == "ball" and d == 6:
            # Both outward axes are at the margin at the first sample.
            # Keep the interior away from it in proportion to the C² taper.
            lb.reshape(-1, d)[:, [1, 4]] = np.maximum(
                lb.reshape(-1, d)[:, [1, 4]], h[0, 1:, [0, 2]].sum(0)[:, None] * 0.006
            )
    if planes:
        # Linearized non-penetration at individual path samples. This does
        # not replace the independent dense narrow phase or forward replay.
        G = np.vstack([G, *[p[0] for p in planes]])
        lb = np.r_[lb, [p[1] for p in planes]]
        ub = np.r_[ub, np.full(len(planes), 1.0e6)]
    if warm is not None:
        start = np.asarray(warm).ravel()
    # Approximate squared joint effort and rate over normalized time.
    speed = inv.rig.speed
    H = inv.H / np.max(np.linalg.eigvalsh(inv.H))
    P = np.diag(1.0 / speed**2) + 0.7 * H
    Q = np.kron(b[1].T @ b[1] + 0.001 * b[2].T @ b[2], P) / 24.0
    target = Rotation.from_rotvec(vec)
    last = None

    def eq(x):
        nonlocal last
        if last is None or not np.array_equal(last[0], x):
            k = x.reshape(modes, d)
            r, j = differential(inv.conn, q0 + b[0] @ k, b[1] @ k, b)
            err = (target.inv() * r).as_rotvec()
            last = x.copy(), err, np.linalg.solve(right_jacobian(err), j)
        return last[1:]

    result = minimize(
        lambda x: (0.5 * x @ Q @ x, Q @ x),
        start,
        method="SLSQP",
        jac=True,
        constraints=[
            dict(type="eq", fun=lambda x: eq(x)[0], jac=lambda x: eq(x)[1]),
            dict(
                type="ineq",
                fun=lambda x: np.r_[G @ x - lb, ub - G @ x],
                jac=lambda x: np.vstack([G, -G]),
            ),
        ],
        options=dict(ftol=2.0e-7, maxiter=52),
    )
    if np.linalg.norm(eq(result.x)[0]) > 0.0001:
        raise ArithmeticError("No converged shape")
    k = result.x.reshape(modes, d)
    for _ in range(6):
        e = (target.inv() * phase(inv, k)).as_rotvec()
        if np.linalg.norm(e) < 3.0e-10:
            break
        _, J = differential(inv.conn, q0 + b[0] @ k, b[1] @ k, b)
        k -= (np.linalg.pinv(J) @ e).reshape(modes, d)
    else:
        raise ArithmeticError("Refinement failed")
    q = q0 + functions(400, modes)[0] @ k
    if np.min(np.minimum(q - low, high - q) / (high - low)) < (0.09999 if preserve_start else 0.1):
        raise ArithmeticError("Reserve")
    return k, q


class Repeat:
    """One continuous integration, including the joins between cycles."""

    def __init__(self, stroke, count):
        self.stroke = stroke
        self.count = count
        self.T = count * stroke.T

    def sample(self, t, T):
        if abs(self.T - T) > 1.0e-8:
            raise ValueError("Retiming")
        i = np.minimum(self.count - 1, np.floor(t / self.stroke.T + 1.0e-9).astype(int))
        ref = self.stroke.sample(t - i * self.stroke.T, self.stroke.T)
        rv = self.stroke.goal.as_rotvec()
        return ref.__class__(
            ref.p,
            ref.v,
            ref.a,
            Rotation.from_rotvec(i[:, None] * rv) * ref.R,
            ref.w,
            ref.alpha,
            ref.q,
            ref.dq,
            ref.ddq,
        )


def construct(key, vec, finish=False):
    p, q, inv, _ = setup(key)
    for repeat in [1] if finish else [1, 2, 3, 4, 6, 8, 12, 16]:
        for seed in range(len(SEEDS)):
            try:
                k, pos = solve(inv, vec / repeat, seed, finish)
                gap = p.clearance(pos)
            except ArithmeticError:
                continue
            r = Rotation.from_rotvec(vec / repeat)
            return Repeat(Stroke(inv.rig, inv.conn, k, r, q0=q), repeat), seed, gap
    raise ValueError(("Cannot synthesize", key, vec / D2R, finish))


def trial(job):
    key, i, finish, angle, res = job
    p, q, inv, _ = setup(key)
    vec = DIRECTIONS[i] * angle * D2R
    plan, seed, gap = construct(key, vec, finish)
    z, s = flight(inv.rig, plan, plan.T, settle=0.0, resolution=res, passive=True)
    final = Rotation.from_quat(z["qpos"][-1, 3:7], scalar_first=True)
    error = float((Rotation.from_rotvec(vec).inv() * final).magnitude() / D2R)
    reset = abs(z["qpos"][-1, 7:] - q).max() / D2R
    if not s["hold_pass"] or error > 0.001 or z["u"].any() or (not finish and reset > 0.001):
        raise ArithmeticError((job, error, reset, s["hold_error_deg"]))
    # All integration frames, including the joints between phases.
    gap = min(gap, p.clearance(z["qpos"][:, 7:]))
    row = dict(
        key=key,
        index=i,
        mode="loop_tail" if finish else "closed",
        goal_deg=angle,
        axis=DIRECTIONS[i].tolist(),
        seed=seed,
        repeats=plan.count,
        resolution=res,
        keys_rad=plan.stroke.keys.tolist(),
        clearance_m=gap,
        final_error_deg=error,
        reset_error_deg=float(reset),
        passed=True,
        **{
            k: s[k]
            for k in (
                "total_s",
                "fuel_kg",
                "work_kJ",
                "peak_rate_deg_s",
                "peak_power_kW",
                "torque_frac",
                "speed_frac",
                "reserve",
                "hold_error_deg",
                "hold_rate_deg_s",
                "hold_speed_m_s",
                "hold_error_m",
                "P_error_Ns",
                "H_error_Nms",
                "energy_error_J",
            )
        },
    )
    print(
        key,
        i,
        row["mode"],
        round(plan.T, 2),
        plan.count,
        round(s["work_kJ"], 2),
        round(error, 8),
        flush=True,
    )
    name = f"{key}_{i:02}_{row['mode']}_{angle}_{res}"
    write(FOLDER / "loops" / (name + ".json"), row)
    if i == 8 and res == 6:
        np.savez_compressed(
            FOLDER / "loops" / (name + ".npz"),
            **{k: z[k] for k in ("t", "qpos", "qvel", "com", "velocity", "H", "tau", "u", "integrals")},
        )
    return row


def scan(workers=8, reuse=False):
    from .mobility import read

    folder = FOLDER / "loops"
    folder.mkdir(parents=True, exist_ok=True)
    jobs = [(k, i, False, 2, 6) for k in SPECS for i in range(26)]
    jobs.extend(
        (r["key"], r["index"], True, 2, 6) for r in read(FOLDER / "rows.json") if not r["passed"]
    )
    jobs.extend((k, 8, False, 2, 12) for k in SPECS)

    def file(job):
        k, i, f, a, r = job
        return folder / (f"{k}_{i:02}_{'loop_tail' if f else 'closed'}_{a}_{r}.json")

    with ProcessPoolExecutor(workers) as pool:
        list(pool.map(trial, [j for j in jobs if not reuse or not file(j).is_file()]))
    rows = [read(file(j)) for j in jobs]
    write(FOLDER / "loops.json", rows)
    table(FOLDER / "loops.csv", rows)
    rank = {}
    for key in SPECS:
        p, q, inv, _ = setup(key)
        A, J = retrace(inv, SEEDS[0], n=400)
        gap = p.clearance(trajectory(q, [A, A * 0.0], np.linspace(0, 1, 401))[0])
        rank[key] = dict(
            seed_deg=SEEDS[0],
            jacobian=J.tolist(),
            singular_values=np.linalg.svd(J, compute_uv=False).tolist(),
            clearance_m=gap,
        )
    write(FOLDER / "rank.json", rank)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--reuse", action="store_true")
    scan(**vars(ap.parse_args()))
