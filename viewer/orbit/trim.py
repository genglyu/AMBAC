"""Fit momentum-neutral shape changes and thrust settings for the five installations.

The web controller treats these as initial guesses. A fresh simulation
checks every proposal with the full moving shell and power arbitration.
"""

import argparse
import json
from pathlib import Path

import casadi as ca
import numpy as np

RAD = np.pi / 180
AXES = dict(W=(1, 0, 0), S=(-1, 0, 0), A=(0, 1, 0), D=(0, -1, 0), U=(0, 0, 1), N=(0, 0, -1))
I = ca.DM.eye(3)
Z = ca.DM.zeros(3)


def rotation(d):
    angle = ca.sqrt(ca.sumsqr(d) + 1e-24)
    K = ca.skew(d / angle)
    return I + ca.sin(angle) * K + (1 - ca.cos(angle)) * (K @ K)


def vector(a):
    return ca.DM(np.asarray(a))


def unit(a):
    return a / ca.norm_2(a)


def nominal(src):
    q = np.array(src["q0"])
    if src["name"] == "zaku":
        q[4:8] = RAD * np.array(src["equipment"]["items"]["launcher"]["arm_deg"])
    return q


def functions(src, *, inertia=False):
    """Use the exported inertial frames, registered lips and actual loadout."""
    n = len(src["q0"])
    q, d = ca.SX.sym("q", n), ca.SX.sym("dq", n)
    joints = src["visual"]["joints"]
    m = list(src["bodyMass"])
    axes, pos, w, u = [I], [Z], [Z], [Z]
    for j, joint in enumerate(joints):
        b = src["parent"][j + 1]
        r = axes[b] @ vector(joint["origin"])
        z = vector(joint["axis"])
        axes.append(axes[b] @ rotation(q[j] * z))
        pos.append(pos[b] + r)
        w.append(w[b] + axes[b] @ z * d[j])
        u.append(u[b] + ca.cross(w[b], r))
    offset = list(map(vector, src["offset"]))
    tensor = list(map(vector, src["tensor"]))
    equipment = src.get("equipment", {})
    for name, item in equipment.get("items", {}).items():
        if name in ("shield", equipment["order"][0]):
            link = "fore_l" if name == "shield" else "fore_r"
            b = 1 + next(i for i, j in enumerate(joints) if j["link"] == link)
            x = item["held_m"]
            R = vector(item.get("held_axis", np.eye(3)))
        else:
            b = 0
            x = item["rack_m"]
            R = vector(item["rack_axis"])
        arm = axes[b] @ vector(x)
        pos.append(pos[b] + arm)
        axes.append(axes[b] @ R)
        w.append(w[b])
        u.append(u[b] + ca.cross(w[b], arm))
        offset.append(vector(item["com"]))
        tensor.append(vector(item["inertia"]))
        m.append(item["mass"])
    counts = range(len(m))
    X = [pos[i] + axes[i] @ offset[i] for i in counts]
    C = sum(m[i] * X[i] for i in counts) / sum(m)
    locked, h = ca.SX.zeros(3, 3), ca.SX.zeros(3)
    for i in counts:
        J = axes[i] @ tensor[i] @ axes[i].T
        r = X[i] - C
        v = u[i] + ca.cross(w[i], X[i] - pos[i])
        locked += J - m[i] * (ca.skew(r) @ ca.skew(r))
        h += J @ w[i] + m[i] * ca.cross(r, v)
    omega = ca.Function("omega", [q, d], [-ca.inv(locked) @ h])
    ports = src["ports"]
    g = ca.SX.sym("g", 2, len(ports))
    columns = []
    for i, p in enumerate(ports):
        b = p["link"]
        at = vector(p["lip"])
        f = unit(vector(p["dir"]))
        x, y = g[0, i], g[1, i]
        if p["drive"] == "pitch":
            f = rotation(ca.vertcat(0, y * 0 + x, 0)) @ f
        if p["drive"] == "hand":
            ex = unit(ca.cross(f, vector([0, 1, 0])))
            ey = ca.cross(f, ex)
            f = unit(f + x * ex + y * ey)
        if p["drive"] in ("skirt", "bell"):
            axis = unit(ca.vertcat(x, y, 1))
            if p["drive"] == "bell":
                K = ca.skew(ca.cross(f, axis))
                pivot = vector(p["pivot"])
                at = pivot + (I + K + K @ K / (1 + ca.dot(axis, f))) @ (at - pivot)
            f = axis
        f = axes[b] @ f
        columns.append(ca.vertcat(f, ca.cross(pos[b] + axes[b] @ at - C, f)))
    out = omega, ca.Function("wrench", [q, g], [ca.horzcat(*columns)]), sum(m)
    return (*out, ca.Function("locked", [q], [locked])) if inertia else out


def limits(src):
    lo, hi = np.array(src["bounds"])
    planes = []
    if src["name"] == "rx78":
        for j, value in {0: -14, 4: -12, 5: 14, 6: 0}.items():
            lo[j] = RAD * value
        for j, value in {3: 65, 7: 63, 9: 30, 11: 80, 15: 30, 17: 80}.items():
            hi[j] = RAD * value
        for j, k, b, c in [(1, 9, 4, 0.18), (5, 15, 5, 0.42)]:
            planes += [({j: 1, k: -1}, b), ({j: 1, k: -1, k - 1: -c}, b - 20 * c)]
    if src["name"] == "zaku":
        lo[4:8] = hi[4:8] = nominal(src)[4:8]
        hi[[10, 11, 15, 17]] = RAD * np.array([5, 79, 41, 79])
        for a, b in src["equipment"]["transfer"]["envelope"]["hip"]:
            planes.append(({14: 1, 17: -a}, b))
    return lo, hi, planes


def nozzle_bounds(p):
    cap = np.tan(p.get("cone", 0) * RAD)
    if p["drive"] == "pitch":
        return [-p["cone"] * RAD, 0], [p["pitchMax"] * RAD, 0]
    if p["drive"] == "bell":
        return [np.tan(p["pitchMin"] * RAD), -cap], [cap, cap]
    return [-cap, -cap], [cap, cap]


class Fit:
    def __init__(self, src, depth, steps=4):
        self.src = src
        self.lo, self.hi, planes = limits(src)
        self.steps = depth
        self.origin = nominal(src)
        n = len(self.origin)
        omega, wrench, self.mass = functions(src)
        ports = src["ports"]
        self.glo, self.ghi = map(np.array, zip(*(nozzle_bounds(p) for p in ports), strict=True))
        self.cap = np.array([p["cap"] for p in ports]) / self.mass
        params = ca.MX.sym("d", n + 7)
        direction = params[:3]
        min_a, straight, penalty = params[3], params[4], params[5]
        drift = params[6]
        previous = params[7:]
        z = ca.MX.sym("path", n, depth)
        g = ca.MX.sym("g", 2, len(ports))
        scale = ca.MX.sym("scale", len(ports))
        self.lbg, self.ubg, rows = [], [], []

        def bound(expr, low=0, high=np.inf):
            rows.append(ca.vec(expr))
            self.lbg.extend([low] * expr.numel())
            self.ubg.extend([high] * expr.numel())

        g_cost = 0
        for i, p in enumerate(ports):
            x, y = g[0, i], g[1, i]
            if p["drive"] in ("hand", "skirt", "bell"):
                bound(ca.sumsqr(g[:, i]), 0, np.tan(p["cone"] * RAD) ** 2)
                g_cost += ca.sumsqr(g[:, i])
            if p["drive"] == "bell":
                margin = x - self.glo[i, 0]
                lim = p["sideSlope"] + p["sideGain"] * margin
                bound(lim - y)
                bound(lim + y)
        for channel in ["hull", "aux", "hand_l", "hand_r"]:
            if channel == "hull":
                indices = [j for j, p in enumerate(ports) if not p["feed"].startswith("hand_")]
                maximum = src["supply"]
            elif channel == "aux":
                indices = [j for j, p in enumerate(ports) if p["aux"]]
                maximum = src["manifold"]
            else:
                indices = [j for j, p in enumerate(ports) if p["feed"] == channel]
                maximum = src["hands"].get(channel, 0)
            if indices:
                bound(ca.sum1(scale[indices]), 0, maximum / self.mass)
        time = ca.MX.sym("t", depth)
        total = 0
        R = I
        # These timing estimates rank guesses. The 120 Hz forward pass
        # computes the actual acceleration, speed, power and stop times.
        inertia = vector(src["motors"]["inertia_kg_m2"])
        for l in range(depth):
            target = z[:, l]
            delta = target - previous
            for coeff, b in planes:
                bound(sum(a * target[j] for j, a in coeff.items()) - b * RAD)
            t = time[l]
            bound(t * t * vector(src["maxAccel"]) * 0.19 - delta)
            bound(t * t * vector(src["maxAccel"]) * 0.19 + delta)
            bound(t * vector(src["maxRate"]) * 0.65 - delta)
            bound(t * vector(src["maxRate"]) * 0.65 + delta)
            bound(t**3 - 6.4 * ca.dot(inertia, delta * delta) / src["motors"]["combined_W"])
            for j in range(steps):
                v = omega(previous + ((j + 0.5) / steps) * delta, delta / steps)
                R = R @ rotation(v)
                total += penalty * 0.065 * (3 - ca.trace(R)) / steps
            total += t + 0.012 * ca.sumsqr(delta)
            previous = target
        wrench_body = wrench(previous, g) @ scale
        vector_world = R @ wrench_body[:3]
        along = ca.dot(vector_world, direction)
        cross = vector_world - direction * along
        bound(along - min_a)
        bound(wrench_body[3:], 0, 0)
        # Use a small lateral corridor to avoid a redundant equality.
        bound(drift * along + 1e-5 - cross)
        bound(drift * along + 1e-5 + cross)
        total += (
            ca.if_else(drift > 1, 3.8 * ca.sumsqr(cross) / (0.0002 + along * along), 0)
            + penalty * (3 - ca.trace(R))
            + 0.002 * g_cost
            + 0.001 * ca.sumsqr(scale)
            - straight * ca.asinh(along)
            + 0.02 * ca.sumsqr(cross)
        )
        xv = ca.vertcat(ca.vec(z), ca.vec(g), scale, time)
        opts = {
            "ipopt.print_level": 0,
            "print_time": False,
            "ipopt.sb": "yes",
            "ipopt.max_iter": 110,
            "ipopt.hessian_approximation": "limited-memory",
            "ipopt.tol": 2e-6,
            "ipopt.acceptable_tol": 1e-5,
            "ipopt.acceptable_iter": 3,
            "ipopt.bound_relax_factor": 0.0,
        }
        self.solver = ca.nlpsol("s", "ipopt", dict(x=xv, f=total, g=ca.vertcat(*rows), p=params), opts)
        self.check = ca.Function("out", [xv, params], [along, cross, wrench_body[3:], R])
        self.xlo = np.r_[np.tile(self.lo, depth), self.glo.ravel(), self.cap * 0, np.full(depth, 0.01)]
        self.xhi = np.r_[np.tile(self.hi, depth), self.ghi.ravel(), self.cap, np.full(depth, 6)]

    def solve(self, code, minimum, weight, penalty, seed, guess=None, initial=None, drift=0):
        rng = np.random.default_rng(seed + 71477)
        n, m = len(self.origin), len(self.cap)
        origin = self.origin if initial is None else initial
        xhi = self.xhi.copy()
        param = np.r_[AXES[code], minimum, weight, penalty, drift / np.sqrt(2), origin]
        g = 0.5 * (self.glo + self.ghi)
        valves = self.cap * 0.15
        if self.src["name"] == "rx78" and seed % 3:
            for i, p in enumerate(self.src["ports"]):
                if "shoulder" in p["name"] and p["name"].endswith("_l"):
                    xhi[self.steps * n + 2 * m + i] = 0
        if guess:
            path = np.array(guess["path"])
            valves = np.array(guess["valves"]) * guess["force"] / self.mass
        else:
            path = rng.uniform(self.lo, self.hi, size=(self.steps, n))
            if seed % 4 == 0:
                path[:] = origin
        x0 = np.r_[path.ravel(), g.ravel(), valves, np.ones(self.steps)]
        out = self.solver(x0=x0, lbx=self.xlo, ubx=xhi, lbg=self.lbg, ubg=self.ubg, p=param)
        x = out["x"].full().ravel()
        con = out["g"].full().ravel()
        viol = max(max(con - self.ubg), max(self.lbg - con), max(x - xhi), max(self.xlo - x))
        if not np.all(np.isfinite(x)) or not viol <= 0.0002:
            return None
        along, cross, moment, R = self.check(x, param)
        path, servo, values, time = np.split(
            x, [self.steps * n, self.steps * n + 2 * m, self.steps * n + 3 * m]
        )
        direction = np.asarray(AXES[code]) * float(along) + cross.full().ravel()
        return dict(
            direction=(direction / np.linalg.norm(direction)).tolist(),
            key=self.src["name"],
            code=code,
            trial=seed,
            stops=self.steps,
            force=self.mass,
            accel=float(along),
            valves=values.tolist(),
            path=path.reshape(self.steps, n).tolist(),
            servo=servo.reshape(m, 2).tolist(),
            facing=float(np.arccos(np.clip(0.5 * (np.trace(R.full()) - 1), -1, 1)) / RAD),
            estimate=float(sum(time)),
            cost=float(out["f"]),
            violation=float(viol),
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", type=Path)
    parser.add_argument("key")
    parser.add_argument("output", type=Path)
    parser.add_argument("--directions", default="WSADUN")
    parser.add_argument("--depth", type=int, default=1)
    parser.add_argument("--drift", type=float, default=0)
    parser.add_argument("--attempts", type=int, default=8)
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--guesses", type=Path)
    args = parser.parse_args()
    src = json.loads(args.models.read_text())["vehicles"][args.key]
    fit = Fit(src, args.depth)
    guesses = []
    if args.guesses:
        for f in sorted(args.guesses.glob(args.key + "-*.json")):
            guesses.extend(json.loads(f.read_text()))
    rows = []
    for code in args.directions:
        srcs = [
            t for t in guesses if t["code"] == code and t["stops"] == args.depth and t["accel"] > 0.02
        ]
        srcs.sort(key=lambda t: t["facing"] + 100 * t["moment"] + 5 * t["drift"] - 10 * t["accel"])
        for i in range(args.start, args.start + args.attempts):
            ratio, weight, penalty = [
                (0.35, 0.4, 1),
                (0.6, 1, 3),
                (0.8, 2, 8),
                (0.18, 0.12, 14),
                (0.95, 7, 0.3),
                (0.5, 1, 18),
            ][i % 6]
            typical = (
                0.55 if args.key in ("rx78", "zaku") else (0.16 if args.key in ("ball", "oggo") else 0.3)
            )
            if code == "U" and args.key in ("rx78", "zaku", "zeong"):
                typical = 1.0
            if code == "W" and args.key == "oggo":
                typical = 3.0
            guess = srcs[i % len(srcs)] if srcs and i % 4 != 3 else None
            item = fit.solve(
                code,
                (ratio * typical if args.drift < 1 else ratio * 0.04),
                weight * (1.8 if args.drift else 1),
                penalty * (3 if code == "S" else 1),
                i,
                guess,
                drift=args.drift,
            )
            if item:
                rows.append(item)
                print(
                    item["key"],
                    code,
                    i,
                    *(round(item[k], 3) for k in ["accel", "facing", "estimate"]),
                    flush=True,
                )
        args.output.write_text(json.dumps(rows) + "\n")
    print("Solved", len(rows))


if __name__ == "__main__":
    main()
