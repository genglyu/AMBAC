"""Train an acceleration and two opposite moments at the same posture.

The body-frame roll axis is the incoming forward direction, pulled back
through the calculated limb motion. It must be a principal axis so that
the paired valve vectors continue working at nonzero spin. Lock the same
gimbal setting for both signs. Check the resulting trajectories and the
plumes separately using catalog_roll.mjs and check_paths.py.
"""

import argparse
import json
from pathlib import Path

import casadi as ca
import numpy as np

from .trim import RAD, I, functions, limits, nominal, nozzle_bounds, rotation, vector


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", type=Path)
    parser.add_argument("key", choices=["zaku", "rx78"])
    parser.add_argument("output", type=Path)
    parser.add_argument("--depth", type=int, default=2)
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--attempts", type=int, default=12)
    parser.add_argument("--warm", type=Path)
    parser.add_argument("--recipes", type=Path, required=True)
    args = parser.parse_args()
    name = args.key
    src = json.loads(args.models.read_text())["vehicles"][name]
    args.output.parent.mkdir(exist_ok=True, parents=True)
    if args.warm and args.depth < 2:
        parser.error("Use at least two stages with a warm start")
    omega, B, mass, locked = functions(src, inertia=True)
    lo, hi, planes = limits(src)
    q0 = nominal(src)
    n = len(q0)
    ports = src["ports"]
    m = len(ports)
    cap = np.array([p["cap"] for p in ports]) / mass
    for i, p in enumerate(ports):
        if p["name"].startswith("shoulder") and p["name"].endswith("_l"):
            cap[i] = 0
    glo, ghi = map(np.array, zip(*(nozzle_bounds(p) for p in ports), strict=True))
    g = ca.MX.sym("g", 2, m)
    depth = args.depth
    states = ca.MX.sym("q", n, depth)
    q = states[:, -1]
    alpha = ca.MX.sym("a")
    speed = ca.MX.sym("v")
    f = ca.MX.sym("u", m, 2)
    pw = ca.MX.sym("p", 3)
    rows, lb, ub = [], [], []

    def bound(x, a=0, b=np.inf):
        rows.append(ca.vec(x))
        lb.extend([a] * x.numel())
        ub.extend([b] * x.numel())

    for i, p in enumerate(ports):
        x, y = g[0, i], g[1, i]
        if p["drive"] == "bell":
            margin = x - glo[i, 0]
            z = p["sideSlope"] + p["sideGain"] * margin
            bound(z - y)
            bound(z + y)
            bound(ca.sumsqr(g[:, i]), 0, np.tan(p["cone"] * RAD) ** 2)
    R = I
    start = vector(q0)
    duration = 0
    for j in range(depth):
        target = states[:, j]
        for coeff, b in planes:
            bound(sum(a * target[i] for i, a in coeff.items()) - b * RAD)
        change = target - start
        duration += ca.sqrt(
            0.005
            + ca.dot(vector(src["motors"]["inertia_kg_m2"]), change * change)
            / src["motors"]["combined_W"]
        )
        for k in range(7):
            R = R @ rotation(omega(start + change * ((k + 0.5) / 7), change / 7))
        start = target
    X = vector([1.0, 0, 0])
    axis = R.T @ X
    L = locked(q) @ axis / mass
    bound((R @ L)[1:], 0, 0)
    for i, sgn in enumerate([1, -1]):
        forces = B(q, g) @ f[:, i]
        bound(forces[:3] - speed * axis, 0, 0)
        bound(forces[3:] - alpha * sgn * L, 0, 0)
        bound(ca.sum1(f[:, i]), 0, src["supply"] / mass)
        aux = [j for j, b in enumerate(ports) if b.get("aux")]
        if aux:
            bound(ca.sum1(f[aux, i]), 0, src["manifold"] / mass)
    objective = (
        pw[0] * (3 - ca.trace(R))
        + pw[1] * duration
        - pw[2] * ca.log(0.02 + speed)
        - ca.log(0.001 + alpha)
        + 0.05 * ca.sumsqr(f)
    )
    x = ca.vertcat(ca.vec(states), ca.vec(g), ca.vec(f), alpha, speed)
    lower = np.r_[np.tile(lo, depth), glo.ravel(), np.zeros(2 * m), 0.003, 0.012]
    upper = np.r_[np.tile(hi, depth), ghi.ravel(), np.tile(cap, 2), 0.8, 6.0]
    opts = {
        "ipopt.print_level": 0,
        "print_time": False,
        "ipopt.sb": "yes",
        "ipopt.max_iter": 190,
        "ipopt.hessian_approximation": "limited-memory",
        "ipopt.tol": 2e-8,
        "ipopt.acceptable_tol": 1e-7,
        "ipopt.acceptable_iter": 4,
        "ipopt.bound_relax_factor": 0.0,
    }
    solve = ca.nlpsol("trial", "ipopt", dict(x=x, f=objective, g=ca.vertcat(*rows), p=pw), opts)
    metrics = ca.Function("stats", [x], [axis, R])
    out = []
    start = args.start
    bank = json.loads(args.recipes.read_text())[name]
    assert bank["urdf"] == src["urdfHash"]
    recipes = bank["poses"]["W"]
    for i in range(start, start + args.attempts):
        rng = np.random.default_rng((499734 if args.warm else 8754) + i)
        seed = recipes[i % len(recipes)]
        path = rng.uniform(lo, hi, (depth, n))
        if i % 5 == 0 and args.warm:
            last = json.loads(args.warm.read_text())[0]
            path[-2:] = np.array(last["path"]) + rng.normal(size=(2, n)) * 0.15
            F = np.mean(last["flows"], axis=0) / mass
        elif i % 3:
            path[-1] = seed["path"][-1]
            F = np.array(seed["forces"]) / mass
        else:
            F = rng.random(m) * cap
        param = [
            [1, 0.4, 0.5],
            [2, 0.8, 0.8],
            [4, 0.25, 1.0],
            [0.1, 0.1, 2.0],
            [9 if args.warm else 0.1, 0.5, 0.2],
        ][i % 5]
        if i >= 36 and not args.warm:
            # The first bank trades tilt against rolling authority.
            # Also sample high axial gain for the Shift objective.
            param = [[0.5, 1.4, 3], [1.5, 0.3, 2.5], [0.1, 0.2, 6], [5, 0.9, 1.2], [0.6, 0.95, 1.8]][
                i % 5
            ]
        x0 = np.r_[path.ravel(), np.array(seed["servo"]).ravel(), F, F, 0.04, 0.3]
        res = solve(x0=x0, lbx=lower, ubx=upper, lbg=lb, ubg=ub, p=param)
        y = res["x"].full().ravel()
        con = res["g"].full().ravel()
        violation = max(max(con - ub), max(lb - con), max(lower - y), max(y - upper))
        if not violation < 1e-6:
            continue
        line, rot = metrics(y)
        qa, gg, ff, a = np.split(y, [depth * n, depth * n + 2 * m, depth * n + 4 * m])
        drift = float(np.arccos(np.clip(line.full().ravel()[0], -1, 1)) / RAD)
        item = dict(
            key=name,
            seed=i,
            sample=f"{name}-roll-{depth}-{'warm' if args.warm else 'direct'}-{i}",
            depth=depth,
            angle=drift,
            path=qa.reshape(depth, n).tolist(),
            servo=gg.reshape(m, 2).tolist(),
            flows=(ff.reshape(2, m) * mass).tolist(),
            axis=line.full().ravel().tolist(),
            alpha=a[0],
            acc=a[1],
            violation=violation,
        )
        out.append(item)
        print(name, i, np.round([a[0] / RAD, a[1], drift], 3), flush=True)
        args.output.write_text(json.dumps(out) + "\n")
    print("n", len(out))


if __name__ == "__main__":
    main()
