"""Reactionless O-20 pre-shaping while the instrument frame stays inertially fixed."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import CubicSpline
from scipy.stats import qmc

from .experiment import save_csv
from .origin_study import write_json
from .release import ramp
from .simulate import clearance
from .soles import HOME
from .spatial import ZERO, Arc, Connection
from .steering import FASTEST, retime
from .verniers import OUT, Rig

# Do not alter the elbow command. Let the other axes share the counter-motion.
MOBILITY = np.array([1.0, 0.55, 0.65, 0.0] * 2 + [1.0, 0.5, 0.6, 0.42, 0.3, 0.25] * 2)
RESERVE = 0.15
BUFFER = 0.025
AXIS = np.array([0.0, 1.0, 0.0])


class Neutral:
    """Project the requested shape displacement onto ker B(q) continuously."""

    def __init__(self, conn, request):
        self.c = conn
        self.delta = np.asarray(request, float) - HOME
        self.end = None

    def velocity(self, q):
        B = self.c.matrices(q)[..., 3:]
        P = B.swapaxes(-1, -2) * MOBILITY[:, None]
        correction = P @ np.linalg.solve(B @ P, (B @ self.delta)[..., None])
        return self.delta - correction[..., 0]

    def rough(self, n=6):
        k = self.velocity
        a = HOME.copy()
        steps = [a]
        for _i in range(n):
            b = k(a) / n
            c = k(a + b / 2) / n
            d = k(a + c / 2) / n
            e = k(a + d) / n
            a = a + (b + 2 * c + 2 * d + e) / 6
            steps.append(a)
        return np.stack(steps)

    def exact(self):
        sol = solve_ivp(
            lambda t, q: self.velocity(q),
            (0.0, 1.0),
            HOME,
            method="DOP853",
            atol=2.0e-13,
            rtol=2.0e-13,
            dense_output=True,
            max_step=0.1,
        )
        if not sol.success:
            raise ValueError(sol.message)
        self.curve = sol.sol
        self.end = sol.y[:, -1]
        return self

    def trajectory(self, n, T=1.0):
        if self.end is None:
            self.exact()
        s, ds, dds = ramp(np.linspace(0, 1, n + 1), np.zeros(1), np.ones(1), T)
        q = self.curve(s[:, 0]).T
        v = self.velocity(q)
        h = 5.0e-6
        curvature = (self.velocity(q + h * v) - self.velocity(q - h * v)) / (2 * h)
        return np.stack([q, v * ds, curvature * ds**2 + v * dds])

    def timing(self, n=400):
        ref = self.trajectory(n)
        arc = Arc(self.c, np.tile(self.end, (3, 1)), n, trajectory=ref)
        m = arc.measures(ZERO)
        T = retime(FASTEST, m)
        return dict(seconds=T, work_kJ=m["work"] / T**2 / 1000, peak_kW=m["peak_power"] / T**3 / 1000)


def copy_elbow(deg):
    q = HOME.copy()
    q[3] = np.deg2rad(deg)
    return q


def symmetric(values):
    arm = values[:4]
    leg = values[4:]
    return np.deg2rad(np.r_[arm, arm, leg, leg])


def samples(n, seed=7104):
    lo = np.array([-52.0, 12.0, -45.0, 63.0, -62.0, 5.0, -46.0, 25.0, -22.0, -35.0])
    hi = np.array([25.0, 67.0, 48.0, 103.0, 15.0, 42.0, 45.0, 96.0, 23.0, 36.0])
    rng = qmc.Sobol(10, scramble=True, seed=seed)
    for row in lo + (hi - lo) * rng.random_base2(n):
        yield symmetric(row)


@lru_cache(maxsize=1)
def system():
    r = Rig()
    return r, Connection(r.m)


def trial(desired, *, degrees=5.0, estimate_time=False):
    rig, c = system()
    curve = Neutral(c, desired)
    path = curve.rough()
    lo, hi = rig.m.jnt_range[1:].T
    slack = np.min(np.minimum(path - lo, hi - path) / (hi - lo))
    if slack < RESERVE:
        return None
    poses = np.tile(rig.m.qpos0, (len(path), 1))
    poses[:, 7:] = path
    gap = clearance(rig.m, poses, 1)
    if gap < 0.088:
        return None
    pose = path[-1]
    geom = rig.geometry(pose, extra=BUFFER, degrees=degrees)
    if not all(geom.clear[-2:]):
        return None
    lp = geom.allocator()
    side = [lp.radial(sign * AXIS)[0] for sign in (1, -1)]
    f = lp.ball()["lower"]
    m = lp.ball(True)["lower"]
    delta = path[-1] - HOME
    approx = 1.875 * max(abs(delta)) / np.deg2rad(90)
    rough = np.linalg.norm(delta)
    prep = 0.0
    work = 0.0
    if estimate_time:
        spline = CubicSpline(np.linspace(0, 1, len(path)), path)
        s, v, a = ramp(np.linspace(0, 1, 21), np.zeros(1), np.ones(1), 1.0)
        ref = np.stack(
            [
                spline(s[:, 0]),
                spline(s[:, 0], 1) * v,
                spline(s[:, 0], 1) * a + spline(s[:, 0], 2) * v * v,
            ]
        )
        dynamics = Arc(c, np.tile(pose, (3, 1)), 20, trajectory=ref).measures(ZERO)
        prep = retime(FASTEST, dynamics)
        work = dynamics["work"] / prep**2 / 1000
    return dict(
        wish=np.asarray(desired).tolist(),
        prep=prep,
        work=work,
        pose=pose.tolist(),
        force_kN=f,
        moment_kNm=m,
        left=side[0],
        right=side[1],
        reserve=slack,
        gap=gap,
        jets=int(sum(geom.clear)),
        min_rate_s=approx,
        travel=rough,
    )


def score(row, goal):
    f, m = row["force_kN"], row["moment_kNm"]
    y = min(row["left"], row["right"])
    if goal == "side":
        a = y + 0.12 * f + 0.015 * m - 2 * max(0, 1.10 - f) - 0.2 * max(0, 4.4 - m)
    elif goal == "sphere":
        a = f + 0.025 * m + 0.04 * y
    elif goal == "quick":
        a = min(f, m / 4) + 0.12 * y - 0.24 * row["min_rate_s"] - 0.05 * row["travel"]
    elif goal == "moment":
        a = m / 4 + 0.14 * f + 0.04 * y
    else:
        raise ValueError(goal)
    return a - 0.026 * row["min_rate_s"] - 0.013 * row["travel"]


SEARCH = ("sphere", "side", "quick", "moment")


def search(workers=8, n=11):
    (OUT / "search").mkdir(exist_ok=True, parents=True)
    requests = [HOME, copy_elbow(65), *samples(n)]
    rng = np.random.default_rng(31407)
    archive = []
    tried = 0
    with ProcessPoolExecutor(max_workers=workers) as pool:
        for i, step in enumerate([10.0, 6.0, 3.0, 1.6, 0.75, 0]):
            tried += len(requests)
            group = [v for v in pool.map(trial, requests, chunksize=4) if v]
            archive.extend(group)
            write_json(OUT / "search" / f"batch_{i}.json", dict(tried=tried, accepted=group))
            print("generation", i, "accepted", len(archive), "of", tried, flush=True)
            requests = []
            for goal in SEARCH:
                top = sorted(archive, key=lambda r: -score(r, goal))[:10]
                best = top[0]
                print(
                    goal,
                    *[
                        f"{best[k]:.3f}"
                        for k in ("force_kN", "moment_kNm", "left", "right", "min_rate_s")
                    ],
                    flush=True,
                )
                if step:
                    for _k in range(100):
                        base = np.array(top[int(rng.random() ** 2 * len(top))]["wish"])
                        perturb = rng.normal(size=20) * np.deg2rad(step)
                        perturb[rng.random(20) < rng.uniform(0.04, 0.84)] = 0.0
                        if not perturb.any():
                            perturb[rng.integers(20)] = np.deg2rad(step)
                        requests.append(base + perturb)
    save_csv(
        OUT / "search" / "ranking.csv",
        [
            dict(
                index=i,
                **{k: v for k, v in x.items() if k not in ("wish", "pose")},
                **{k: score(x, k) for k in SEARCH},
            )
            for i, x in enumerate(archive)
        ],
    )
    write_json(
        OUT / "search" / "final.json",
        {k: sorted(archive, key=lambda r: -score(r, k))[:8] for k in SEARCH},
    )


def robust_trial(wish):
    return trial(wish, degrees=7.0, estimate_time=True)


def objective(row, goal):
    f, m = row["force_kN"], row["moment_kNm"]
    y = min(row["left"], row["right"])
    t = row["prep"]
    if goal == "rapid":
        return -t - 2 * np.sqrt(6.0 / max(0.002, f)) + 0.035 * m + 0.08 * y
    if goal == "standby":
        return min(f, 0.25 * m) + 0.16 * f + 0.025 * m + 0.06 * y - 0.042 * t - 0.0004 * row["work"]
    if goal == "clear":
        return -t - 2 * np.sqrt(1.2 / max(0.002, y)) + 0.07 * f + 0.025 * m
    raise ValueError(goal)


def robust_search(workers, n):
    folder = OUT / "search"
    folder.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(83612)
    requests = []
    for q in samples(n, 107):
        requests.append(q)
        center = copy_elbow(rng.uniform(64, 73))
        middle = center + (q - center) * rng.uniform(0.04, 0.48)
        middle[3] = center[3]
        requests.append(middle)
    archive = []
    goals = ("rapid", "standby", "clear")
    tried = 0
    with ProcessPoolExecutor(max_workers=workers) as pool:
        for i, step in enumerate([8.0, 5.0, 3.0, 1.8, 0.9, 0.45, 0.2, 0]):
            tried += len(requests)
            group = [v for v in pool.map(robust_trial, requests, chunksize=5) if v]
            archive.extend(group)
            write_json(folder / f"wide_{i}.json", dict(tried=tried, accepted=group))
            print("wide", i, "accepted", len(archive), "of", tried, flush=True)
            requests = []
            for goal in goals:
                top = sorted(archive, key=lambda r: -objective(r, goal))[:12]
                best = top[0]
                print(
                    goal,
                    *[
                        f"{best[k]:.3f}"
                        for k in ("force_kN", "moment_kNm", "left", "right", "prep", "work")
                    ],
                    flush=True,
                )
                if step:
                    for _k in range(122):
                        base = np.array(top[int(rng.random() ** 2 * len(top))]["wish"])
                        perturb = rng.normal(size=20) * np.deg2rad(step)
                        perturb[rng.random(20) < rng.uniform(0.05, 0.9)] = 0.0
                        if not perturb.any():
                            perturb[rng.integers(20)] = np.deg2rad(step)
                        requests.append(base + perturb)
    write_json(
        folder / "wide.json", {k: sorted(archive, key=lambda r: -objective(r, k))[:8] for k in goals}
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=10)
    p.add_argument("--power", type=int, default=11)
    p.add_argument("--wide", action="store_true")
    args = p.parse_args()
    if args.wide:
        robust_search(args.workers, args.power)
    else:
        search(args.workers, args.power)
