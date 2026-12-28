"""Joint motion and RCS torque during the same 30 degree geodesic endpoint task.

A candidate shape contributes a natural (zero-momentum) rotation U. Superpose
the remaining rotation on the left in inertial space. The momentum transported
by the jets then follows from the *moving* locked inertia. Rollout is always a
free-body integration, never a prescribed base trajectory.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import fcl
import mujoco as mj
import numpy as np
from scipy.optimize import minimize
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from .authority import DIRECTIONS
from .build import write
from .clearance import frames
from .common import D2R, G0, ISP
from .cycle import functions
from .envelope import swept_cone
from .flight import PERIOD as TICK
from .flight import flight
from .mobility import read, table
from .morph_loop import phase
from .morph_turn import DiscreteTurn, setup
from .morphology import DIRECTORY, SPECS
from .path import Ref
from .slew import Stroke, step
from .strategy import PREFERENCES

BASE = DIRECTORY / "hybrid"
GOAL = Rotation.from_rotvec(30.0 * D2R * DIRECTIONS[8])
PERIOD = 6.0
SETTLE = 2.0


class Mixed:
    def __init__(self, inv, k):
        R = phase(inv, k)
        self.internal = Stroke(inv.rig, inv.conn, k, R, q0=inv.q0)
        self.residual = DiscreteTurn(inv.q0, (GOAL * R.inv()).as_rotvec())

    def sample(self, t, T):
        a = self.internal.sample(t, T)
        b = self.residual.sample(t, T)
        # For R=V U, body rate is w_U + U^-1 w_V. Differentiation
        # produces the transport term even if both axes are fixed locally.
        w = a.R.inv().apply(b.w)
        alpha = a.alpha + a.R.inv().apply(b.alpha) - np.cross(a.w, w)
        alpha[t >= T] = 0.0
        return Ref(a.p, a.v, a.a, b.R * a.R, a.w + w, alpha, a.q, a.dq, a.ddq)


def unit_cost(r, q):
    """Lower bound on scalar impulse per pure torque.

    The hull-mounted RCS are axial. At zero net force every valve can only
    be balanced by opposite valves. Splitting flow into such pairs gives
    all torque/unit-thrust vertices if individual capacity is relaxed.
    """
    x = r.at(q)
    ids = np.flatnonzero(r.usable)
    points = []
    for j in ids:
        if r.bodies[j] != 1:
            raise ValueError("Requires hull RCS")
        for i in ids[ids < j]:
            if np.linalg.norm(x.n[i] + x.n[j]) < 1.0e-8:
                points.append(np.cross(x.r[i] - x.r[j], x.n[i]) * 0.5)
    plane = ConvexHull(np.array(points)).equations
    if plane[:, 3].max() >= 0:
        raise ArithmeticError("RCS hull not full-dimensional")
    return np.unique(np.round(plane[:, :3] / (-plane[:, 3:]), 10), axis=0)


class Estimate:
    def __init__(self, inv, r, T=PERIOD, n=24):
        self.inv = inv
        self.T = T
        self.n = n
        self.b = functions(n * 2)
        self.u = np.linspace(0.0, 1.0, n + 1)
        self.s, self.v, _ = step(self.u)
        self.facets = unit_cost(r, inv.q0)
        self.speed = inv.rig.speed
        self.L = np.diag(1.0 / self.speed)

    def momentum(self, k):
        q = self.inv.q0 + self.b[0] @ k
        dq = self.b[1] @ k
        I, h = self.inv.conn.momentum(q, dq)
        w = np.linalg.solve(I, -h[:, :, None])[:, :, 0]
        dt = 1.0 / self.n
        a, b, c = w[:-1:2], w[1::2], w[2::2]
        rv = (a + 4.0 * b + c) * dt / 6.0 + np.cross(a, c) * (dt**2 / 12.0)
        steps = Rotation.from_rotvec(rv).as_matrix()
        U = np.empty((self.n + 1, 3, 3))
        U[0] = np.eye(3)
        for j in range(self.n):
            U[j + 1] = U[j] @ steps[j]
        residual = (GOAL * Rotation.from_matrix(U[-1]).inv()).as_rotvec()
        R = Rotation.from_rotvec(self.s[:, None] * residual).as_matrix() @ U
        H = (R @ I[::2] @ U.transpose(0, 2, 1) @ residual) * (self.v[:, None] / self.T)
        # Approximate body angular impulse at the midpoint of each bin.
        dH = (np.diff(H, axis=0)[:, None] @ ((R[1:] + R[:-1]) * 0.5))[:, 0]
        demand = (dH @ self.facets.T).max(axis=1)
        return demand.sum() / (G0 * ISP), demand.max() * self.n / self.T

    def optimize(self, initial, penalty, lock):
        inv = self.inv
        d = len(inv.q0)
        lo, hi = inv.rig.range
        L = lo + 0.113 * (hi - lo) - inv.q0
        H = hi - 0.113 * (hi - lo) - inv.q0
        if inv.rig.key == "ball":
            H[[0, 3]] = np.deg2rad(76.0) - inv.q0[[0, 3]]
            H[[2, 5]] = np.deg2rad(96.0) - inv.q0[[2, 5]]
        if inv.rig.key == "zeong":
            L[[1, 4]] = np.deg2rad(4.0) - inv.q0[[1, 4]]
        seed = initial.copy().ravel()
        allowed = np.ones((2, d), bool)
        if lock:
            allowed[:, [2, 5]] = False
        allowed = allowed.ravel()

        def keys(x):
            y = np.zeros(len(allowed))
            y[allowed] = x
            return y.reshape(2, -1)

        A = np.kron(self.b[0, 1:-1], np.eye(d))[:, allowed]
        V = np.kron(self.b[1], self.L)[:, allowed] / self.T
        W = np.kron(self.b[2], np.diag(1.0 / inv.rig.effort) @ inv.H)[:, allowed] / self.T**2
        G = np.vstack([A, -A, V, -V, W, -W])
        bound = np.r_[
            np.tile(H, len(A) // d),
            np.tile(-L, len(A) // d),
            np.full(2 * len(V), 0.84),
            np.full(2 * len(W), 0.75),
        ]
        base = self.momentum(np.zeros_like(initial))[0]

        def cost(x):
            k = keys(x)
            fuel, peak = self.momentum(k)
            return 100.0 * (
                fuel / base + penalty * x @ x + 3.0 * max(0.0, peak / inv.rig.bank - 0.77) ** 2
            )

        r = minimize(
            cost,
            seed[allowed],
            method="SLSQP",
            constraints=dict(type="ineq", fun=lambda x: bound - G @ x, jac=lambda x: -G),
            options=dict(maxiter=48, ftol=2.0e-5),
        )
        if np.max(G @ r.x - bound) > 1.0e-5:
            raise ArithmeticError("Candidate outside limits")
        return keys(r.x), r.nit


class Exposure:
    """Test every selected hull RCS frustum against the moving mechanism."""

    def __init__(self, p):
        self.p = p
        r = p.rig("rcs")
        x = r.at(p.q)
        self.m = r.m
        m = self.m
        self.d = mj.MjData(m)
        self.ids = np.flatnonzero(r.usable)
        self.names = r.names
        self.nozzles = []
        self.boxes = [fcl.CollisionObject(fcl.Box(*(2 * s))) for s in m.geom_size]
        self.basis = frames(x.n)
        for i in self.ids:
            if r.bodies[i] != 1:
                raise ValueError("Expected hull valve")
            c = swept_cone(0.03, 0.0)
            c.setTransform(fcl.Transform(self.basis[i].copy(), x.r[i].copy()))
            self.nozzles.append(c)
        self.r = x.r[self.ids].copy()
        self.axes = x.n[self.ids].copy()
        self.ng = r.ng
        self.req = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)

    def clear(self, qs):
        # Cull impossible box / frustum contacts with a bounding sphere.
        d = self.d
        N = len(qs)
        P = np.empty((N, self.m.ngeom, 3))
        R = np.empty((*P.shape, 3))
        free = np.ones((N, self.ng), bool)
        for k, q in enumerate(qs):
            d.qpos[7:] = q
            mj.mj_fwdPosition(self.m, d)
            P[k] = d.geom_xpos
            R[k] = d.geom_xmat.reshape(-1, 3, 3)
        for j, b in enumerate(self.boxes):
            delta = self.r - P[:, j, None]
            h = (delta * self.axes).sum(-1)
            lat = (delta * delta).sum(-1) - h * h
            rad = np.linalg.norm(self.m.geom_size[j])
            limit = rad + (0.03 + np.maximum(0.0, h + rad) * np.tan(5.0 * D2R)) / np.cos(np.pi / 24.0)
            hits = (h + rad >= 0.032) & (h - rad < 34.02) & (lat <= limit * limit)
            if self.m.geom_bodyid[j] == 1:
                hits[1:] = False
            for k, l in np.argwhere(hits):
                b.setTransform(fcl.Transform(R[k, j].copy(), P[k, j].copy()))
                if fcl.collide(self.nozzles[l], b, self.req, fcl.CollisionResult()):
                    if self.m.geom_bodyid[j] == 1:
                        free[:, self.ids[l]] = False
                    else:
                        free[k, self.ids[l]] = False
        return free


@lru_cache(maxsize=3)
def exposure(key):
    return Exposure(setup(key)[0])


def validate(key, name, k, resolution=4, T=PERIOD):
    p, q, inv, _ = setup(key)
    plan = Mixed(inv, k)
    pos = plan.sample(np.arange(0.0, T + 0.0001, 0.01), T).q
    p.clearance(pos)
    r = p.rig("rcs")
    step = 0.01 / resolution
    stride = round(TICK / step)
    ticks = round((T + SETTLE) / TICK)
    fine = plan.sample(np.arange(ticks * stride + 1) * step, T).q
    free = exposure(key).clear(fine)
    # One integration sample on either side and both endpoints of a hold.
    gates = np.stack([free[max(0, j * stride - 1) : (j + 1) * stride + 2].all(0) for j in range(ticks)])
    blocked = [r.names[j] for j in np.flatnonzero(~gates.all(0))]
    z, s = flight(r, plan, T, resolution=resolution, settle=SETTLE, reserve=0.88, gates=gates)
    if not s["hold_pass"]:
        raise ValueError(("Cannot hold", s["hold_error_deg"]))
    if s["reserve"] < 0.10:
        raise ValueError("Joint reserve")
    gap = p.clearance(z["qpos"][:, 7:])
    actual = exposure(key).clear(z["qpos"][:, 7:])
    if np.any((z["u"] > 0.0001) & ~actual):
        raise ValueError("Unscreened plume")
    if np.any((z["u"][:-1] > 0.0001) & ~actual[1:]):
        raise ValueError("Unscreened plume at valve boundary")
    z["gates"] = gates
    error = float(
        (GOAL.inv() * Rotation.from_quat(z["qpos"][-1, 3:7], scalar_first=True)).magnitude() / D2R
    )
    if error > 0.001 or z["u"][:, ~r.aux].any():
        raise AssertionError("Hybrid verification")
    row = dict(
        key=key,
        name=name,
        blocked=blocked,
        clearance_m=gap,
        resolution=resolution,
        internal_deg=(plan.internal.goal.as_rotvec() / D2R).tolist(),
        target_deg=(GOAL.as_rotvec() / D2R).tolist(),
        keys_rad=k.tolist(),
        joint_range_deg=(np.ptp(z["qpos"][:, 7:], axis=0) / D2R).tolist(),
        final_error_deg=error,
        reset_error_deg=float(abs(z["qpos"][-1, 7:] - q).max() / D2R),
        passed=True,
        **{
            a: s[a]
            for a in (
                "route_s",
                "total_s",
                "fuel_kg",
                "work_kJ",
                "peak_rate_deg_s",
                "peak_power_kW",
                "torque_frac",
                "speed_frac",
                "jet_frac",
                "reserve",
                "hold_error_deg",
                "hold_rate_deg_s",
                "hold_speed_m_s",
                "hold_error_m",
                "P_error_Ns",
                "H_error_Nms",
                "energy_error_J",
                "path_error_deg",
                "step_s",
            )
        },
    )
    for pref, loss in PREFERENCES.items():
        row["j_" + pref] = loss.total(s["total_s"], s["fuel_kg"], s["work_kJ"])
    return z, row


def plan(job):
    key, mode, penalty, seed = job
    p, q, inv, rcs = setup(key)
    e = Estimate(inv, rcs)
    start = np.array(read(DIRECTORY / "turns/loops" / f"{key}_08_closed_2_6.json")["keys_rad"]) * seed
    if mode == "locked":
        k = start
        n = 0
    else:
        k, n = e.optimize(start, penalty, mode == "elbows_fixed")
    label = f"{key}_{mode}_{penalty}_{seed}"
    errors = []
    for scale in (1.0, 0.85, 0.65, 0.45, 0.25, 0.10):
        try:
            z, row = validate(key, mode, scale * k)
        except (ArithmeticError, ValueError, AssertionError) as exc:
            errors.append(str(exc)[:125])
            continue
        row.update(id=label, penalty=penalty, seed=seed, iterations=n, scale=scale, retries=errors)
        write(BASE / "trials" / (label + ".json"), row)
        print(
            label,
            scale,
            "kg",
            round(row["fuel_kg"], 3),
            "kJ",
            round(row["work_kJ"], 3),
            round(row["j_balanced"], 5),
            flush=True,
        )
        return row
    raise ArithmeticError((label, errors))


def study(workers=8):
    (BASE / "trials").mkdir(exist_ok=True, parents=True)
    jobs = [(k, "locked", 0, 0) for k in SPECS]
    jobs.extend(
        (k, m, penalty, seed)
        for k in SPECS
        for m in ("hybrid", "elbows_fixed")
        for penalty in (0.0004, 0.015, 0.035, 0.0625, 0.12, 0.30, 0.60, 1.0, 2.0, 4.0)
        for seed in (0.0, 0.8)
    )
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(plan, jobs))
    result = {}
    for key in SPECS:
        choices = [v for v in rows if v["key"] == key]
        locked = choices[0]
        selected = dict(
            locked=locked,
            fuel=min(choices, key=lambda r: r["fuel_kg"]),
            balanced=min(choices, key=lambda r: r["j_balanced"]),
            elbows_fixed=min((v for v in choices if v["name"] != "hybrid"), key=lambda r: r["fuel_kg"]),
        )
        for role, item in selected.items():
            z, fine = validate(key, role, np.array(item["keys_rad"]), resolution=8)
            np.savez_compressed(
                BASE / (key + "_" + role + ".npz"),
                gates=z["gates"],
                **{
                    k: z[k][::4]
                    for k in ("t", "qpos", "qvel", "com", "velocity", "H", "tau", "u", "integrals")
                },
            )
            item["fine"] = dict(
                fuel_kg=fine["fuel_kg"], work_kJ=fine["work_kJ"], hold_error_deg=fine["hold_error_deg"]
            )
        result[key] = selected
    write(BASE / "summary.json", result)
    write(BASE / "trials.json", rows)
    table(BASE / "trials.csv", rows, [k for k in rows[0] if k != "fine"])


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=10)
    study(**vars(ap.parse_args()))
