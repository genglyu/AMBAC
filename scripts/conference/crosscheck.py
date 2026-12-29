"""Independent numerical checks for the attitude derivation, before any servo simulation.

The reference ODE consumes the registered body's *full* six-dimensional
momentum equation.  Separately we sum per-link spin and orbital momentum
using Jacobians at the link centers of mass.  Neither check optimizes a shape.
"""

import argparse
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.integrate import solve_ivp
from scipy.spatial.transform import Rotation

from ambac.spatial import integrate
from ambac.steering import differential, right_jacobian
from ambac.twin.control.gate import file_digest
from ambac.twin.control.spline_clock import clamped, grid
from ambac.twin.design_data import ORDER
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import TARGET
from ambac.twin.ms_trim import FLIGHT
from ambac.twin.slew import omega
from scripts.conference.media import OUT, pack, read

SEED = 20280720
SUBDIVISIONS = (4, 8, 16, 32, 64, 100, 128)
TOLERANCES = (2e-11, 2e-13)


def cross_matrix(x):
    return np.cross(x, np.eye(3)).T


class Body:
    def __init__(self, model):
        self.model = model
        self.state = mj.MjData(model)
        self.mass = np.empty((model.nv, model.nv))
        if not np.array_equal(self.state.qpos[:7], [0, 0, 0, 1, 0, 0, 0]):
            raise ValueError("Expected an identity frame at the origin")

    def rate(self, q, dq):
        m, d = self.model, self.state
        d.qpos[7:] = q
        mj.mj_fwdPosition(m, d)
        mj.mj_fullM(m, d, self.mass)
        return np.linalg.solve(self.mass[:6, :6], -self.mass[:6, 6:] @ dq)[3:]

    def components(self, q):
        """Only read transforms, inertial parameters and hinge Jacobians, never qM."""
        m, d = self.model, self.state
        d.qpos[7:] = q
        mj.mj_fwdKinematics(m, d)
        jp = np.empty((3, m.nv))
        jr = np.empty_like(jp)
        center = np.average(d.xipos, weights=m.body_mass, axis=0)
        orbital, spin = np.zeros((2, 3, m.nv - 3))
        for i in range(1, m.nbody):
            mj.mj_jacBodyCom(m, d, jp, jr, i)
            frame = d.ximat[i].reshape(3, 3)
            spin += (frame * m.body_inertia[i]) @ frame.T @ jr[:, 3:]
            orbital += m.body_mass[i] * cross_matrix(d.xipos[i] - center) @ jp[:, 3:]
        return spin, orbital, center

    def reference(self, q0, spline, pieces, tol):
        def rhs(s, y):
            w = self.rate(q0 + spline(s), spline(s, 1))
            return 0.5 * np.r_[-y[1:] @ w, y[0] * w + np.cross(y[1:], w)]

        # Restart each local solve at the knots so that its error
        # estimator sees a smooth polynomial instead of a change of piece.
        y, evaluations = np.array([1.0, 0.0, 0.0, 0.0]), 0
        for i in range(pieces):
            r = solve_ivp(
                rhs,
                (i / pieces, (i + 1) / pieces),
                y,
                method="DOP853",
                rtol=tol,
                atol=tol * 0.02,
                first_step=0.25 / pieces,
                max_step=0.25 / pieces,
            )
            if not r.success:
                raise ArithmeticError(r.message)
            y, evaluations = r.y[:, -1], evaluations + r.nfev
        return Rotation.from_quat(y, scalar_first=True), evaluations


def compose(w, mode):
    """The same samples with or without local or global noncommutativity."""
    a, b, c = w[:-1:2], w[1::2], w[2::2]
    v = (a + 4 * b + c) / (6 * len(a))
    if mode == "sum":
        return Rotation.from_rotvec(v.sum(axis=0))
    if mode == "simpson":
        r = np.eye(3)
        for u in Rotation.from_rotvec(v).as_matrix():
            r = r @ u
        return Rotation.from_matrix(r)
    if mode != "magnus":
        raise ValueError(mode)
    return integrate(w)


def distance(r, p):
    return float(np.rad2deg((r.inv() * p).magnitude()))


def derivative(inv, x, closed, seed):
    rng = np.random.default_rng(seed)
    # Use an interior variation with nontrivial endpoint residual to test dLog.
    count = len(x)
    width = count - int(closed)
    b = grid(count, count * (4 if inv.rig.key in ("oggo", "zeong") else 6))[:, :, :width]
    y = 0.72 * x[:width]

    def residual(t):
        w = omega(inv.conn, inv.q0 + b[0] @ t, b[1] @ t)
        return (TARGET.inv() * integrate(w)).as_rotvec()

    r, j = differential(inv.conn, inv.q0 + b[0] @ y, b[1] @ y, b)
    e = (TARGET.inv() * r).as_rotvec()
    j = np.linalg.solve(right_jacobian(e), j)
    errors = []
    for _ in range(16):
        u = rng.normal(size=y.shape)
        u /= np.linalg.norm(u)
        actual = j @ u.ravel()
        approx = [(residual(y + h * u) - residual(y - h * u)) / (2 * h) for h in (1e-4, 1e-5)]
        errors.append([float(np.linalg.norm(a - actual)) for a in approx])
    return dict(
        seed=seed,
        paths=16,
        norm_rad=float(np.linalg.norm(e)),
        columns=j.shape[1],
        max_abs=np.max(errors, axis=0).tolist(),
        median_abs=np.median(errors, axis=0).tolist(),
    )


def one(key, x, closed, seed):
    name = key + FLIGHT[key][0]
    _, rig, _, inv = initial(name)
    m = len(x)
    if closed != bool(np.all(x[-1] == 0)):
        raise ValueError("Shape policy changed")
    body, spline = Body(rig.m), clamped(x)
    independent = [body.reference(inv.q0, spline, m, tol) for tol in TOLERANCES]
    ref = independent[-1][0]
    discrepancy = distance(ref, independent[0][0])
    endpoint = distance(ref, TARGET)
    if discrepancy > 1e-6 or endpoint > 1e-5:
        raise ArithmeticError((key, closed, discrepancy, endpoint))
    comparisons = []
    for q in inv.q0 + spline(np.linspace(0, 1, 17)):
        spin, orbital, center = body.components(q)
        expected = inv.conn.matrices(q)
        comparisons.append(np.linalg.norm(spin + orbital - expected) / np.linalg.norm(expected))
    if max(comparisons) > 1e-11:
        raise ArithmeticError("Spin and orbital terms disagree")
    series = []
    for n in SUBDIVISIONS:
        s = np.linspace(0, 1, n * m + 1)
        w = omega(inv.conn, inv.q0 + spline(s), spline(s, 1))
        errors = {mode: distance(ref, compose(w, mode)) for mode in ("magnus", "simpson", "sum")}
        series.append(dict(subdivisions=n, **errors))
    gradient = derivative(inv, x, closed, seed)
    if max(gradient["max_abs"]) > 2e-5:
        raise ArithmeticError("Discrepant shape derivative")
    return dict(
        vehicle=key,
        calibration=name,
        closed=closed,
        pieces=m,
        reference_vs_target_deg=endpoint,
        reference_vs_coarser_deg=discrepancy,
        reference_evaluations=[k[1] for k in independent],
        relative_component_error=float(max(comparisons)),
        convergence_deg=series,
        gradient=gradient,
    )


def geometry(key):
    _, rig, ch, inv = initial(key + FLIGHT[key][0])
    body = Body(rig.m)
    spin, orbital, center = body.components(inv.q0)
    total = spin + orbital
    a = -np.linalg.solve(total[:, :3], total[:, 3:])
    mass = rig.m.body_mass
    rotational = np.linalg.eigvalsh(total[:, :3])
    if np.max(np.abs(center - ch.x.com + ch.x.pos[:3])) > 1e-8:
        raise ArithmeticError("Origin and COM differ from calibration")
    return dict(
        kg=float(mass.sum()),
        hull_kg=float(rig.m.body("hull").mass[0]),
        center_m=center.tolist(),
        principal_kgm2=rotational.tolist(),
        inertia=total[:, :3].tolist(),
        spin=spin.tolist(),
        orbital=orbital.tolist(),
        reaction=a.tolist(),
        effective_eigenvalues=np.linalg.eigvalsh(inv.H).tolist(),
        joints=[rig.m.joint(i + 1).name for i in range(len(inv.q0))],
        initial_deg=np.rad2deg(inv.q0).tolist(),
        limits_deg=np.rad2deg(rig.range).T.tolist(),
        nm=rig.effort.tolist(),
        speed_deg_s=np.rad2deg(rig.speed).tolist(),
    )


def study(folder):
    source = {name: file_digest(folder / (name + ".json")) for name in ("shapes", "closed")}
    free = read(folder / "shapes.json")["trajectories"]
    closed = {c["vehicle"]: c["controls"] for c in read(folder / "closed.json")["checks"]}
    records = []
    for key in ORDER:
        for reset in (False, True):
            x = (closed[key] if reset else free[key + "-08"])["offsets_rad"]
            row = one(key, np.array(x), reset, SEED + len(records))
            records.append(row)
            print(key, reset, row["reference_vs_target_deg"], row["gradient"]["max_abs"], flush=True)
    return dict(
        source=source,
        script=file_digest(Path(__file__)),
        tolerances=TOLERANCES,
        samples_per_path=17,
        geometry={key: geometry(key) for key in ORDER},
        records=records,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=OUT / "data")
    p = parser.parse_args()
    pack(p.data / "crosscheck.json", study(p.data))
