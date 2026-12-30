"""Search a separate thrust-only reference at the loaded, joint-locked pose."""

import argparse
import json
from itertools import product
from pathlib import Path

import casadi as ca
import numpy as np

from viewer.orbit.trim import RAD, I, rotation, vector


class Fixed:
    def __init__(self, record, intervals=9, steps=5, duration=17.25):
        n = self.n = intervals
        self.ticks = ticks = int(duration * 120 / n)
        t = ticks / 120
        mass = record["mass"]
        W = vector(record["W"]).T
        inv = vector(mass * np.linalg.inv(np.reshape(record["I"], (3, 3))))
        cap = np.array(record["cap"]) * t / mass
        self.cap = cap
        m = len(cap)
        u = ca.MX.sym("u", m, n)
        goal = ca.MX.sym("R", 3, 3)
        R = I
        X = ca.DM.zeros(3)
        V = ca.DM.zeros(3)
        H = ca.DM.zeros(3)
        tests = []
        lim = np.tile(cap, (n, 1))
        h = t / steps
        for i in range(n):
            if i == 0:
                lim[i, np.asarray(record["slew"]) > 0] = 0
            tests.append(ca.sum1(u[:, i]) / (record["supply"] * t / mass))
            aux = np.flatnonzero(record["feeds"]).tolist()
            if aux:
                tests.append(ca.sum1(u[aux, i]) / (record["aux"] * t / mass))
            wrench = W @ u[:, i] / steps
            for j in range(steps):
                w = inv @ R.T @ H
                mid = R @ rotation(0.5 * h * w)
                torque = mid @ wrench[3:]
                force = mid @ wrench[:3]
                H += 0.5 * torque
                V += 0.5 * force
                X += h * V
                V += 0.5 * force
                R = R @ rotation(h * (inv @ mid.T @ H))
                H += 0.5 * torque
                if j + 1 == steps or j == steps // 2:
                    tests.append(ca.sumsqr(X) / 0.48**2)
        tests.append(ca.sumsqr(V) / 0.047**2)
        tests.append(ca.sumsqr(X + V * max(2, 18 - n * t)) / 0.48**2)
        w = inv @ R.T @ H
        tests.append(ca.sumsqr(w) / (0.47 * RAD) ** 2)
        first = ca.sumsqr(R - goal)
        last = ca.sumsqr(R @ rotation((18 - n * t) * w) - goal)
        cost = 50 * (first + last) + 0.0001 * ca.sum1(ca.vec(u)) + 0.0001 * ca.sumsqr(u)
        self.upper = lim.ravel()
        self.details = ca.Function("check", [u, goal], [first, last, w, X, V])
        opts = {
            "ipopt.print_level": 0,
            "ipopt.max_iter": 220,
            "ipopt.sb": "yes",
            "ipopt.tol": 1e-7,
            "ipopt.acceptable_tol": 1e-5,
            "ipopt.acceptable_iter": 4,
            "ipopt.bound_relax_factor": 0.0,
            "print_time": False,
        }
        self.solve = ca.nlpsol(
            "turn", "ipopt", dict(x=ca.vec(u), g=ca.vertcat(*tests), f=cost, p=goal), opts
        )

    def turn(self, axis, seed):
        g = rotation(vector(axis) / np.linalg.norm(axis) * RAD * 30)
        guess = np.zeros(len(self.upper))
        if seed:
            guess = np.random.default_rng(seed).uniform(0, 0.045, len(guess)) * np.minimum(1, self.upper)
        fit = self.solve(x0=guess, p=g, lbg=-np.inf, ubg=1, lbx=0, ubx=self.upper)
        force = np.array(fit["x"]).reshape(self.n, -1)
        first, last, w, x, v = self.details(force.T, g)
        gap = max(0, float(ca.mmax(fit["g"])) - 1)
        return dict(
            axis=axis,
            seed=seed,
            ticks=self.ticks,
            status=self.solve.stats()["return_status"],
            gap=gap,
            error_deg=np.sqrt(0.5 * max(float(first), float(last))) / RAD,
            rate_deg_s=float(ca.norm_2(w)) / RAD,
            dx=float(ca.norm_2(x)),
            dv=float(ca.norm_2(v)),
            inputs=force.tolist(),
        )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("layout", type=Path)
    cli.add_argument("key")
    cli.add_argument("output", type=Path)
    cli.add_argument("--seed", type=int, default=0)
    cli.add_argument("--intervals", type=int, default=9)
    cli.add_argument("--duration", type=float, default=17.25)
    cli.add_argument(
        "--focus", type=Path, help="Only revisit near misses or successes in an earlier sweep"
    )
    args = cli.parse_args()
    d = json.loads(args.layout.read_text())[args.key]
    solver = Fixed(d, intervals=args.intervals, duration=args.duration)
    focus = (
        {tuple(t["axis"]) for t in json.loads(args.focus.read_text()) if t["error_deg"] < 3}
        if args.focus
        else None
    )
    rows = []
    for axis in product([-1, 0, 1], repeat=3):
        if any(axis) and (focus is None or axis in focus):
            row = solver.turn(axis, args.seed)
            rows.append(row)
            print(
                axis,
                round(row["error_deg"], 2),
                round(row["rate_deg_s"], 2),
                row["status"],
                round(row["gap"], 6),
                flush=True,
            )
            args.output.write_text(json.dumps(rows) + "\n")


if __name__ == "__main__":
    main()
