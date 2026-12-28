"""Retain a binary firing tape. Correct the terminal state with small joint excursions.

This is offline feedforward refinement. A linearized 12-state momentum model
proposes adjustments. Only fresh free-base MuJoCo rollouts count as results.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .experiment import save_csv
from .omni import Flight, check_levels
from .omni_audit import record
from .omni_map import GUARD, make
from .omni_sweep import relative_speed
from .omni_valves import pulsed
from .spatial import Connection, rotation
from .verniers import OUT, lengths

WINDOWS = ((0.46, 0.71), (0.60, 0.85), (0.73, 0.98), (0.85, 1.12))
SPREAD = tuple((a, a + 0.28) for a in np.linspace(0.17, 0.81, 6))
PULSE = np.polynomial.Polynomial([0, 0, 0, 64, -192, 192, -64])
STEP = np.polynomial.Polynomial([0, 0, 0, 10, -15, 6])


def profile(t, route, windows):
    """Smooth lobes for a small orientation change, and a small final pointing correction."""
    phi = []
    for a, b in (*windows, (1.0 + 1.0 / route, 1.0 + 2.6 / route)):
        d = (b - a) * route
        x = np.clip((t - a * route) / d, 0.0, 1.0)
        p = STEP if a >= 1.0 else PULSE
        phi.append(np.stack([p.deriv(j)(x) / d**j for j in range(3)]))
    return np.stack(phi, axis=-1)


def skew(x):
    m = np.zeros((len(x), 3, 3))
    m[:, 2, 1], m[:, 0, 2], m[:, 1, 0] = x.T
    return m - np.swapaxes(m, -1, -2)


def sensitivity(f, windows=WINDOWS):
    """World variation [attitude, H, v, p] around a locked-joint nominal run.

    With dR=[eta]R, eta' = R inv(I) R^T (dH+[H]eta)
        -R inv(I)(dI*w+B*dqdot). Moments are about the moving mass center.
    H'=R M and m v'=R F. Commands are held exactly, including every switch.
    """
    a = f.runs[0].data
    rig = f.rig
    conn = Connection(rig.m)
    q = a["qpos"][0, 7:]
    g = rig.geometry(q)
    A = conn.matrices(q[None])[0]
    inv = np.linalg.inv(A[:, :3])
    dq = 1.0e-5 * np.eye(len(q))
    dI = (conn.matrices(q + dq) - conn.matrices(q - dq))[:, :, :3] / 2.0e-5

    def load(y):
        geom = rig.geometry(y)
        return np.vstack([geom.moment, geom.force])

    dW = np.stack([(load(q + h) - load(q - h)) / 2.0e-5 for h in dq], axis=-1)
    # SI. The force array is measured in N, the tape consists of exact ones or zeros.
    U = np.rint(lengths(a["jet_force"][:-1].reshape(len(a["t"]) - 1, -1, 3)) * 0.001) * 1000
    R = rotation(a["qpos"][:, 3:7]).as_matrix()
    R = 0.5 * (R[:-1] + R[1:])
    w = 0.5 * (a["qvel"][:-1, 3:6] + a["qvel"][1:, 3:6])
    h = 0.5 * (a["H"][:-1] + a["H"][1:])
    t = 0.5 * (a["t"][:-1] + a["t"][1:])
    dt = a["t"][1]
    alpha = profile(t, f.stats["route_s"], windows)
    W = np.einsum("nij,nj->ni", R, U @ g.moment.T)
    Y = np.einsum("nij,nj->ni", R, U @ g.force.T) / rig.mass
    G = R @ inv
    L = G @ R.transpose(0, 2, 1)
    S = np.zeros((len(t), 12, 12))
    S[:, :3, :3] = L @ skew(h)
    S[:, :3, 3:6] = L
    S[:, 3:6, :3] = -skew(W)
    S[:, 6:9, :3] = -skew(Y)
    S[:, 9:, 6:9] = np.eye(3)
    B = np.zeros((len(t), 12, len(q)))
    B[:, :3] = -G @ np.einsum("aij,nj->nia", dI, w)
    B[:, 3:6] = R @ np.einsum("nq,iqj->nij", U, dW[:3])
    B[:, 6:9] = R @ np.einsum("nq,iqj->nij", U, dW[3:]) / rig.mass
    V = -G @ A[:, 3:]
    J = np.zeros((12, alpha.shape[-1] * len(q)))
    for j in np.flatnonzero(t >= windows[0][0] * f.stats["route_s"] - dt):
        D = B[j, :, None, :] * alpha[0, j, :, None]
        D[:3] += V[j, :, None, :] * alpha[1, j, :, None]
        slope = S[j] @ J + D.reshape(J.shape)
        J += dt * (slope + 0.5 * dt * S[j] @ slope)
    return J


def terminal(f):
    a = f.runs[0].data
    err = rotation(a["qpos"][-1, 3:7]) * rotation(f.stats["goal"]).inv()
    return np.r_[
        err.as_rotvec(), a["H"][-1], a["com_vel"][-1], a["com"][-1] - f.center - f.stats["target_m"]
    ]


class Tape:
    def __init__(self, base, coeff, resolution, windows):
        self.windows = windows
        self.q = base.runs[0].data["qpos"][0, 7:].copy()
        s = base.stats
        self.rig = base.rig
        self.supply = base.supply
        self.coeff = coeff
        self.T = s["total_s"]
        self.route = s["route_s"]
        self.factor = resolution
        data = base.runs[0].data
        self.levels = np.rint(lengths(data["jet_force"].reshape(len(data["t"]), -1, 3)) * 0.001)
        self.log = []
        self.steps = (len(self.levels) - 1) * resolution

    def command(self, m, d, step):
        return self.levels[step // self.factor]

    def curve(self, n, T):
        u = profile(np.linspace(0, T, n + 1), self.route, self.windows) @ self.coeff
        u[0] += self.q
        return u

    def verify(self, run, levels, stage_rates):
        ref = self.curve(2 * self.steps, self.T)
        rates = abs(ref[1]).max(0) + 0.006
        if np.max(stage_rates - rates) > 0 or run.stats["tracking_error_deg"] > 1.0e-5:
            raise AssertionError("Joint path out of tolerance")
        if np.max(abs(levels - self.levels[np.arange(len(levels)) // self.factor])) > 1.0e-8:
            raise AssertionError("Pulse sequence changed")
        # Group consecutive slots. Prove clearance for any port active anywhere
        # in that interval, including all inter-sample motion of its cover.
        speed = relative_speed(self.rig, rates)
        gap = np.inf
        ticks = len(levels) - 1
        span = max(1, int(np.floor(0.060 * ticks / self.T)))

        def examine(i, j):
            nonlocal gap
            u = levels[i:j]
            fired = u.max(0) > 0.5
            if not fired.any():
                return
            dt = self.T * (j - i) / ticks * 0.5
            g = self.rig.geometry(ref[0, i + j], extra=GUARD + speed * (dt + 3.0e-5))
            if np.any(fired & ~g.clear) and j - i > 1:
                k = (i + j) // 2
                examine(i, k)
                examine(k, j)
                return
            check_levels(g, self.supply, u)
            gap = min(gap, g.clearance[fired].min() + GUARD)

        for i in range(0, ticks, span):
            examine(i, min(ticks, i + span))
        return gap


def adjusted(baseline, coeff, *, resolution=1, windows=WINDOWS):
    tape = Tape(baseline, coeff, resolution, windows)
    s = baseline.stats
    rig, supply = make("arm")
    f = Flight(rig, supply, tape.q, baseline.start, resolution)
    f.phase("shaped", tape.T, curve=tape.curve, law=tape, steps=tape.steps, check_motion=True)
    f.finish(rotation(s["goal"]), np.array(s["target_m"]), pointing=False, strict=False)
    log = f.runs[0].data
    for key in (
        "stance",
        "mount",
        "warm",
        "prep_s",
        "fault",
        "fault_s",
        "detection_s",
        "route_s",
        "period_s",
        "replan",
    ):
        f.stats[key] = s[key]
    f.stats.update(
        kind="shaped",
        tracking=False,
        bit_ms=tape.T / (len(tape.levels) - 1) * 1.0e3,
        coeff=coeff.tolist(),
        windows=windows,
        max_delta_deg=float(np.rad2deg(abs(log["qpos"][:, 7:] - tape.q).max())),
        end_delta_deg=float(np.rad2deg(abs(log["qpos"][-1, 7:] - tape.q).max())),
    )
    if abs(s["fuel_kg"] - f.stats["fuel_kg"]) > 1.0e-7:
        raise AssertionError("Impulse count changed")
    return f


def tracking_envelope(f):
    from scipy.spatial.transform import Rotation

    log = f.runs[0].data
    x = np.minimum(1.0, log["t"] / f.stats["route_s"])
    h = (x**3 * (10 + x * (-15 + 6 * x)))[:, None]
    angles = rotation(f.stats["goal"]).as_rotvec()
    diff = Rotation.from_rotvec(h * angles).inv() * rotation(log["qpos"][:, 3:7])
    err = log["com"] - f.center - h * np.asarray(f.stats["target_m"])
    return dict(
        peak_tracking_deg=np.max(np.rad2deg(diff.magnitude())),
        peak_tracking_mm=lengths(err).max() * 1000,
    )


def refine(base, *, steps=4, penalty=0.0, kinetic=0.0, windows=WINDOWS):
    J = sensitivity(base, windows)
    rig = base.rig
    q = base.runs[0].data["qpos"][0, 7:]
    A = Connection(rig.m).matrices(q[None])[0]
    K = np.linalg.solve(A[:, :3], A[:, 3:])
    rig.geometry(q)
    M = rig.inertia
    reduced = M[6:, 6:] - M[6:, :6] @ np.linalg.solve(M[:6, :6], M[:6, 6:])
    W = np.eye(20) + penalty * K.T @ K + kinetic * reduced / 1.0e5
    L = np.linalg.inv(np.linalg.cholesky(W)).T
    weights = np.kron(np.eye(len(windows) + 1), L)
    weights[-20:, -20:] = np.eye(20) * 0.02
    weighted = J @ weights
    scale = 1 / lengths(weighted)
    C = weights @ np.linalg.pinv(weighted * scale[:, None]) * scale[None, :]
    if np.max(abs(np.eye(12) - J @ C)) > 1.0e-5:
        raise ValueError("Rank-deficient firing sequence")
    coeff = np.zeros((len(windows) + 1, 20))
    f = base
    for j in range(steps):
        step = -(C @ terminal(f)).reshape(coeff.shape)
        coeff += step
        f = adjusted(base, coeff.copy(), windows=windows)
        f.stats["iterations"] = j + 1
        if (
            f.stats["arrived"]
            and f.stats["hold_error_deg"] < 0.0002
            and f.stats["hold_velocity_m_s"] < 2.0e-6
        ):
            break
    return f


def correct(base, method):
    if method == "spread":
        return refine(base, penalty=8500.0, kinetic=2.0, windows=SPREAD)
    if method == "late":
        return refine(base)
    raise ValueError("Unknown trim method")


def corrected(width, fault, method, *, resolution=1):
    if method == "locked":
        f = pulsed(width, fault=fault, resolution=resolution)
        f.stats.update(kind="binary", bit_ms=width, method=method, max_delta_deg=0.0)
    else:
        b = pulsed(width, fault=fault)
        f = correct(b, method)
        if resolution > 1:
            f = adjusted(
                b, np.array(f.stats["coeff"]), resolution=resolution, windows=f.stats["windows"]
            )
        f.stats["method"] = method
    f.stats.update(tracking_envelope(f))
    return f


def compare(job):
    width, fault = job
    base = pulsed(width, fault=fault)
    rows = []
    for method in ("locked", "late", "spread"):
        if method == "locked":
            f = base
            finer = pulsed(width, fault=fault, resolution=2)
        else:
            f = correct(base, method)
            finer = adjusted(base, np.array(f.stats["coeff"]), resolution=2, windows=f.stats["windows"])
        s = f.stats
        if s["arrived"] != finer.stats["arrived"]:
            raise AssertionError("Step-dependent stopping result")
        info = dict(
            bit_ms=width,
            fault=fault,
            method=method,
            **record(s),
            **tracking_envelope(f),
            max_delta_deg=s.get("max_delta_deg", 0),
            end_delta_deg=s.get("end_delta_deg", 0),
            iterations=s.get("iterations", 0),
            delta_angle_deg=abs(finer.stats["hold_error_deg"] - s["hold_error_deg"]),
            delta_m=abs(finer.stats["hold_position_m"] - s["hold_position_m"]),
        )
        rows.append(info)
        print(width, fault, method, s["arrived"], s["hold_error_deg"], flush=True)
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8)
    args = p.parse_args()
    jobs = [(w, f) for w in (10.0, 5.0, 2.0, 1.0) for f in (False, True)]
    with ProcessPoolExecutor(args.workers) as pool:
        save_csv(OUT / "trim.csv", sum(pool.map(compare, jobs), []))


if __name__ == "__main__":
    main()
