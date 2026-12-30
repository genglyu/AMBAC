"""Fit short rest-to-rest turns with real jets and synchronized limb acceleration.

Use dimensionless time u = t/T and piecewise linear dq/du. Forces are
scaled by T² so the angular solution is invariant under retiming. Every
result is only a warm start. Integrate it with actual actuators, interference,
propulsion, power and the requested limits before considering it for flight.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import casadi as ca
import numpy as np

from viewer.orbit.trim import RAD, I, functions, limits, nominal, rotation, vector


class Fit:
    def __init__(self, src, stages=5, steps=3, mode="mixed", transient=False, horizon=18):
        self.src = src
        self.horizon = horizon
        self.stages = n = stages
        self.q0 = q0 = nominal(src)
        lo, hi, planes = limits(src)
        steer = mode == "vector"
        zeong = src["name"] == "zeong"
        if steer and zeong:
            lo = np.maximum(lo, RAD * np.array([-48, 7, 0] * 2))
            hi = np.minimum(hi, RAD * np.array([13, 48, 52] * 2))
        omega, wrench, mass, J = functions(src, inertia=True)
        self.mass = mass
        m = len(q0)
        ports = src["ports"]
        self.jets = jets = []
        for i, b in enumerate(ports):
            if mode == "pure":
                continue
            if src["name"] == "zeong":
                if steer:
                    if b["drive"] == "hand" and b["name"] not in (
                        "hand_4_r",
                        "hand_4_l",
                        "hand_1_l",
                        "hand_3_r",
                    ):
                        continue
                elif b["drive"] != "skirt" and not b["name"].startswith("hand_4"):
                    continue
            elif b["drive"] != "fixed" and not steer:
                continue
            if src["name"] == "rx78" and b["name"].startswith("shoulder") and b["name"].endswith("_l"):
                continue
            if mode == "side" and not b["name"].startswith(("rcs_", "crown_")):
                continue
            jets.append(i)
        k = len(jets)
        self.cap = np.array([ports[j]["cap"] for j in jets]) / mass
        goal = ca.MX.sym("goal", 3, 3)
        rate = ca.MX.sym("rate", m, n - 1)
        thrust = ca.MX.sym("thrust", k, n)
        T = ca.MX.sym("T")
        price = ca.MX.sym("cost", 4)
        rows, lb, ub = [], [], []

        def bound(v, l=0, h=np.inf):
            rows.append(ca.vec(v))
            lb.extend(np.broadcast_to(l, v.numel()))
            ub.extend(np.broadcast_to(h, v.numel()))

        def pose_bound(q):
            bound(q, lo, hi)
            for coeff, b in planes:
                bound(sum(a * q[i] for i, a in coeff.items()) - b * RAD)

        H = ca.DM.zeros(3)
        X = ca.DM.zeros(3)
        V = ca.DM.zeros(3)
        cost_work = cost_angle = cost_jet = 0.0
        # Each rate represents joint travel per *segment*. The midpoint
        # Bernstein coefficient remains inside the joint envelope.
        rate_full = ca.horzcat(ca.DM.zeros(m), rate, ca.DM.zeros(m))
        q = vector(q0)
        R = I
        self.servo = np.zeros((len(ports), 2))
        if steer:
            # Registered-frame directions with clearance in a sweep
            # through ready and braced arm poses. Recheck every tick.
            hands = dict(
                hand_1_l=(0.063, 0.308),
                hand_4_l=(0.321, -0.037),
                hand_3_r=(0.053, -0.261),
                hand_4_r=(0.268, -0.220),
            )
            for i, b in enumerate(ports):
                if b["drive"] == "pitch":
                    self.servo[i, 0] = -0.213
                elif b["drive"] == "bell":
                    self.servo[i, 0] = np.tan(RAD * 14.0)
                elif b["drive"] == "skirt":
                    self.servo[i, :] = (
                        0.85 * np.tan(RAD * b["cone"]) * np.array([np.cos(i * 2.4), np.sin(i * 2.4)])
                    )
                elif b["name"] in hands:
                    self.servo[i] = hands[b["name"]]
        servo = vector(self.servo.T)
        a0 = vector(src["maxAccel"])
        v0 = vector(src["maxRate"])
        inertia = vector(src["motors"]["inertia_kg_m2"])
        self.par = par = ca.vertcat(ca.vec(goal), price)
        gap = T / n
        # Work with one step of the angular and linear momentum dynamics.
        for j in range(n):
            v = rate_full[:, j]
            w = rate_full[:, j + 1]
            a = w - v
            if j and j + 1 < n:
                pose_bound(q + 0.5 * v)
            if j:
                bound(v0 * gap * 0.85 + v)
                bound(v0 * gap * 0.85 - v)
            bound(0.61 * a0 * gap**2 + a)
            bound(0.61 * a0 * gap**2 - a)
            work = ca.dot(inertia, a * a)
            bound(0.85 * gap**3 - work * 0.65 / src["motors"]["combined_W"])
            cost_work += work / (gap**2 * src["motors"]["combined_W"])
            f = thrust[:, j]
            if k:
                bound(vector(self.cap) * T * T - f)
                aux = [i for i, b in enumerate(jets) if ports[b]["aux"]]
                if aux:
                    bound(src["manifold"] / mass * T**2 - ca.sum1(f[aux]))
                main = [i for i, b in enumerate(jets) if not ports[b]["feed"].startswith("hand_")]
                if main:
                    bound(src["supply"] / mass * T**2 - ca.sum1(f[main]))
                cost_jet += ca.sum1(f) / (n * T)
            h = 1 / (steps * n)
            for it in range(steps):
                s = (it + 0.5) / steps
                qt = q + s * v + 0.5 * s * s * a
                dq = (v + s * a) * n
                ang = omega(qt, dq)
                if k:
                    inv = mass * ca.inv(J(qt))
                    mid = R @ rotation(0.5 * h * (ang + inv @ R.T @ H))
                    W = wrench(qt, servo)[:, jets] @ f
                    tau = mid @ W[3:]
                    force = mid @ W[:3]
                    H += 0.5 * h * tau
                    ang += inv @ mid.T @ H
                    H += 0.5 * h * tau
                    V += 0.5 * h * force
                    X += h * V
                    V += 0.5 * h * force
                R = R @ rotation(h * ang)
            q = q + 0.5 * (w + v)
            pose_bound(q)
            if k:
                # Some opposing pulses can undo a temporary velocity
                # change. Bound the entire excursion and separately
                # constrain the terminal velocity and the ensuing coast.
                bound(1 - ca.sumsqr(V) / (T * (0.68 if transient else 0.024)) ** 2)
                bound(1 - ca.sumsqr(X) / (0.395 if transient else 0.28) ** 2)
            if j < n - 1:
                cost_angle += (3 - ca.trace(R)) + (3 - ca.trace(goal.T @ R))
        err = goal.T @ R
        bound(ca.vertcat(err[1, 0] - err[0, 1], err[2, 0] - err[0, 2], err[2, 1] - err[1, 2]), 0, 0)
        bound(ca.trace(err), 2.8)
        if k:
            bound(H, 0, 0)
            if horizon == 18:
                bound(1 - ca.sumsqr(V) / (0.021 * T) ** 2)
                bound(1 - ca.sumsqr(X + V * horizon / T) / 0.43**2)
            else:
                # A conservative axis box lies within the terminal ball.
                # Component constraints avoid a steep squared residual at
                # long coast times during the first optimisation iterations.
                bound(X + V * horizon / T, -0.24, 0.24)
                bound(V / T, -0.011, 0.011)
        objective = price[0] * T + price[1] * cost_angle / n + price[2] * cost_work + price[3] * cost_jet
        objective += 1e-4 * (ca.sumsqr(rate) + ca.sumsqr(thrust))
        self.lb = lb
        self.ub = ub
        self.low = np.r_[0.28, np.full(m * (n - 1), -5.6), np.zeros(k * n)]
        duration_limit = 12 if horizon == 18 else 26
        self.high = np.r_[
            duration_limit, np.full(m * (n - 1), 5.6), np.tile(self.cap * duration_limit**2, n)
        ]
        z = ca.vertcat(T, ca.vec(rate), ca.vec(thrust))
        if steer:
            for i, b in enumerate(jets):
                v = ports[b].get("speed") or 1.0
                wait = np.linalg.norm(self.servo[b]) / RAD / v
                if wait > 0:
                    count = int(np.ceil(wait * n / (2.4 if zeong else 1.6)))
                    for j in range(count):
                        self.high[1 + m * (n - 1) + k * j + i] = 0
        options = {
            "ipopt.print_level": 0,
            "print_time": False,
            "ipopt.sb": "yes",
            "ipopt.max_iter": 160 if self.horizon == 18 else 120,
            "ipopt.hessian_approximation": "limited-memory",
            "ipopt.tol": 5e-7,
            "ipopt.acceptable_tol": 1e-5,
            "ipopt.acceptable_iter": 4,
            "ipopt.bound_relax_factor": 0.0,
        }
        self.solve = ca.nlpsol(
            "solve", "ipopt", dict(x=z, g=ca.vertcat(*rows), f=objective, p=par), options
        )
        self.y = ca.Function("details", [z, par], [err, H, V, X, cost_work, cost_jet])

    def run(self, axis, angle, seed, price, earlier=None):
        rng = np.random.default_rng(seed)
        m = len(self.q0)
        k = len(self.jets)
        n = self.stages
        v = rng.normal(size=(n - 1, m)) * 0.15
        if self.src["name"] == "zaku":
            v[:, 4:8] = 0
        x = np.r_[
            2.0 if self.horizon == 18 else 6.0, v.ravel(), np.tile(np.minimum(self.cap, 0.0001), n)
        ]
        if earlier is not None:
            assert (
                earlier["urdf"] == self.src["urdfHash"]
                and earlier["axis"] == axis
                and earlier["angle"] == angle
            )
            assert np.shape(earlier["rates"]) == (n - 1, m)
            x = np.r_[earlier["T"], np.ravel(earlier["rates"]), np.zeros(k * n)]
        R = np.array(rotation(vector(axis) * RAD * angle))
        params = np.r_[R.T.ravel(), price]
        t0 = time.monotonic()
        r = self.solve(x0=x, p=params, lbx=self.low, ubx=self.high, lbg=self.lb, ubg=self.ub)
        outcome = self.solve.stats()
        y = np.array(r["x"]).ravel()
        e, h, u, d, a, b = self.y(y, params)
        err = float(ca.norm_fro(e - I))
        gap = max(np.max(np.array(r["g"]).ravel() - self.ub), np.max(self.lb - np.array(r["g"]).ravel()))
        T = y[0]
        f = np.zeros((n, len(self.src["ports"])))
        f[:, self.jets] = y[1 + m * (n - 1) :].reshape(n, k)
        print(
            self.src["name"],
            seed,
            round(time.monotonic() - t0, 3),
            outcome["return_status"],
            outcome["iter_count"],
            "violation",
            round(float(gap), 7),
            "err",
            round(err, 8),
            "t",
            round(T, 2),
            "u",
            round(float(ca.norm_2(u) / T), 4),
            "h",
            round(float(ca.norm_2(h) / T), 7),
            "Ns/kg",
            round(float(b), 4),
            "J/P",
            round(float(a), 3),
            flush=True,
        )
        if not np.isfinite(gap) or gap > (1e-4 if self.horizon == 18 else 0.02):
            return None
        return dict(
            urdf=self.src["urdfHash"],
            servo=self.servo.tolist(),
            axis=axis,
            angle=angle,
            seed=seed,
            price=price,
            T=T,
            rates=y[1 : 1 + m * (n - 1)].reshape(n - 1, m).tolist(),
            force=f.tolist(),
        )


def main():
    p = argparse.ArgumentParser()
    p.add_argument("models", type=Path)
    p.add_argument("key")
    p.add_argument("output", type=Path)
    p.add_argument("--mode", choices=["mixed", "pure", "side", "vector"], default="mixed")
    p.add_argument("--transient", action="store_true")
    p.add_argument("--stages", type=int, default=5)
    p.add_argument("--steps", type=int, default=3)
    p.add_argument("--angle", type=float, default=30.0)
    p.add_argument("--horizon", type=int, choices=[18, 60], default=18)
    p.add_argument("--warm-dir", type=Path)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--start", type=int, default=0)
    p.add_argument("--design", choices=["cube", "sphere"], default="cube")
    p.add_argument("--count", type=int, default=3)
    args = p.parse_args()
    src = json.loads(args.models.read_text())["vehicles"][args.key]
    fit = Fit(src, args.stages, args.steps, args.mode, args.transient, args.horizon)
    if args.design == "sphere":
        z = np.linspace(-0.95, 0.95, 24)
        phi = np.arange(24) * (3 - np.sqrt(5)) * np.pi + 0.452
        radial = np.sqrt(1 - z * z)
        directions = np.stack((radial * np.cos(phi), radial * np.sin(phi), z), axis=1)
    else:
        directions = [
            [i, j, k] for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1) if i or j or k
        ]
    warm = {}
    if args.warm_dir:
        for path in sorted(args.warm_dir.glob(args.key + "-pure-*.json")):
            for g in json.loads(path.read_text()):
                warm[tuple(g["axis"])] = g
    out = []
    for i in range(args.start, min(len(directions), args.start + args.count)):
        seed = args.seed + i
        axis = directions[i]
        axis = (np.array(axis) / np.linalg.norm(axis)).tolist()
        prior = warm.get(tuple(axis))
        item = fit.run(
            axis,
            args.angle,
            seed,
            [[1, 0.30, 0.09, 0.20], [1, 0.15, 0.025, 0.02], [1, 0.45, 0.22, 0.5]][args.seed % 3],
            prior,
        )
        if item is not None:
            if prior and "original" in prior:
                item["trial_s"] = prior["original"]
            if args.transient:
                item["transient"] = True
            if args.horizon == 60:
                item["long"] = True
            out.append(item)
        args.output.write_text(json.dumps(out) + "\n")


if __name__ == "__main__":
    main()
