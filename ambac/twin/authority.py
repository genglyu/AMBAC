"""Guaranteed translation force at fixed attitude and posture.

For a given posture the ideal one-way throttles span a convex polytope
of forces. Impose zero COM moment *and* the motor torques needed to keep
all 20 joints still. An inner hull and supporting LPs bracket the radius
of its largest ball centred at zero. No geometry from a skin is used.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import lru_cache
from itertools import product

import numpy as np
from scipy.spatial import ConvexHull
from scipy.stats import qmc

from . import OUT
from .boost import aligned, burn
from .build import write
from .clearance import audit
from .common import D2R, unit
from .effort import Vehicle
from .path import ready
from .strategy import RIGS, SEED

DIRECTIONS = unit([p for p in product((-1, 0, 1), repeat=3) if any(p)])
SHOULDER = ("rcs_side_l", "rcs_side_r")


def stance(course, name):
    if name == "ready":
        return replace(course, fixed=True)
    if name not in ("omni", "deploy"):
        raise ValueError("Unknown fixed or deployed posture")
    file = OUT / "authority.json"
    if not file.exists():
        raise ValueError("Generate the common posture with python -m ambac.twin.authority")
    q = np.array(json.loads(file.read_text())["search"]["pose_deg"])
    return replace(
        course,
        fixed=True,
        posture=tuple((q - ready() / D2R).tolist()),
        deploy=0.22 if name == "deploy" else 0.0,
    )


class ForceSet:
    """Force in kN, angular momentum about the COM held constant at zero."""

    def __init__(self, rig, q):
        self.rig = rig
        self.q = q
        x = rig.at(q)
        self.B = x.B
        # With zero angular and joint velocities and accelerations, root
        # acceleration is exactly F / m. Each joint balances inertial load
        # minus the generalized force of jets on all its descendant links.
        self.G = rig.M[6:, :3] @ x.B[:3] / rig.mass - x.D
        self.A = np.vstack([x.B[3:], rig.aux, self.G])
        self.hi = np.r_[np.zeros(3), rig.bank * 0.001, rig.effort * 0.001]
        self.lo = np.r_[np.zeros(3), -np.inf, -rig.effort * 0.001]

    def support(self, n):
        u = self.rig.lp.solve(-n @ self.B[:3], self.A, self.lo, self.hi, self.rig.cap)
        return self.B[:3] @ u, u

    def ray(self, n):
        """Maximum force parallel to n. Support points may have side loads."""
        x = self.rig.at(self.q, accel=n)
        u, peak = self.rig.allocate(x, peak=True)
        u = u / peak
        F = self.rig.mass * 0.001 / peak
        if np.max(abs(self.B @ u * 0.001 - np.r_[n * F, np.zeros(3)])) > 1e-6:
            raise AssertionError("Bad force direction")
        if np.max(abs(self.G @ u) / self.rig.effort) > 1.000001:
            raise AssertionError("Motor overloaded")
        return F, u

    def radius(self, tolerance=1.0e-6, certificate=False):
        axes = np.vstack([np.eye(3), -np.eye(3)])
        points = [self.support(n) for n in axes]
        for _ in range(200):
            all_f = np.array([np.zeros(3), *[v[0] for v in points]])
            if np.linalg.matrix_rank(all_f) < 3:
                raise ArithmeticError("Insufficient independent actuators")
            hull = ConvexHull(all_f)
            facet = hull.equations[np.argmax(hull.equations[:, 3])]
            n = facet[:3]
            lower = max(0.0, float(-facet[3]))
            vertex, u = self.support(n)
            upper = float(n @ vertex)
            if upper < lower - 1.0e-7:
                raise ArithmeticError("Inconsistent force supports")
            if upper - lower <= tolerance:
                result = dict(
                    radius_kN=lower, upper_kN=upper, weak_normal=n.tolist(), queries=len(points) + 1
                )
                if certificate:
                    result["vertices_kN"] = all_f.tolist()
                    result["levels_kN"] = [
                        np.zeros(self.rig.ng).tolist(),
                        *[v[1].tolist() for v in points],
                    ]
                    result["weak_max_kN"] = u.tolist()
                return result
            points.append((vertex, u))
        raise ArithmeticError("Support iteration limit")


@lru_cache(maxsize=4)
def hardware(key, variant):
    return Vehicle(key, variant)


def score(task):
    i, q = task
    score = []
    for k, v in RIGS:
        rig = hardware(k, v)
        if not audit(k, q, rig.usable)["passed"]:
            return None
        score.append(ForceSet(rig, q).radius(tolerance=1e-4)["radius_kN"])
    return i, q, min(score), score


def limits():
    # Left-right symmetry. Angles chosen inside a 10% travel margin.
    bounds = np.array(
        [
            [-25, 25],
            [14, 55],
            [-21, 21],
            [16, 65],
            [0, 41],
            [6, 24],
            [-20, 20],
            [12, 70],
            [-18, 18],
            [-40, 45],
        ]
    )
    return bounds


def expand(q):
    return np.column_stack([np.tile(q[:, :4], 2), np.tile(q[:, 4:], 2)])


def generate(power=10):
    bounds = limits()
    x = qmc.Sobol(10, scramble=True, seed=SEED + 7).random_base2(power)
    q = D2R * qmc.scale(x, *bounds.T)
    return np.vstack([ready(), expand(q)])


def search(workers, power):
    """Multi-start local search from the strongest all-layout postures.
    All criteria here are computed solely from the mechanical references.
    """
    q = generate(power)
    bounds = limits() * D2R
    rng = np.random.default_rng(SEED + 8)
    counts = [0, 0]
    with ProcessPoolExecutor(workers) as pool:

        def evaluate(candidates):
            start = counts[0]
            rows = list(pool.map(score, enumerate(candidates, start), chunksize=4))
            counts[0] += len(rows)
            counts[1] += sum(r is not None for r in rows)
            return rows

        results = [row for row in evaluate(q) if row is not None]
        results.sort(key=lambda y: -y[2])
        local = results[:6]
        initial = local[0][2]
        trace = [initial]
        # Per-seed coordinate and mixed perturbations, then greedy selection.
        for scale in (0.16, 0.12, 0.08, 0.08, 0.06, 0.04, 0.03, 0.02, 0.02, 0.01, 0.005, 0.0025, 0.001):
            candidates = []
            for _, pose, _, _ in local:
                centre = pose[[0, 1, 2, 3, 8, 9, 10, 11, 12, 13]]
                delta = np.vstack([np.eye(10), -np.eye(10), rng.uniform(-1.0, 1.0, (12, 10))])
                q1 = centre + delta * scale * np.ptp(bounds, axis=1)
                candidates.extend(expand(np.clip(q1, *bounds.T)))
            grown = evaluate(candidates)
            for i, row in enumerate(local):
                option = [p for p in grown[i * 32 : (i + 1) * 32] if p is not None]
                local[i] = max([row, *option], key=lambda p: p[2])
            trace.append(max(r[2] for r in local))
    index, champion, minimum, per = max(local, key=lambda p: p[2])
    return champion, dict(
        seed=SEED + 7,
        sobol_plus_ready=len(q),
        candidates=counts[0],
        clear=counts[1],
        index=index,
        pose_deg=(champion / D2R).tolist(),
        minimum_kN=minimum,
        per_layout_kN=per,
        trace_kN=trace,
        finalist_deg=[(r[1] / D2R).tolist() for r in local],
    )


def trial(rig, q, name, *, validate=False):
    check = audit(rig.key, q, rig.usable)
    if not check["passed"]:
        raise ArithmeticError(check)
    field = ForceSet(rig, q)
    info = field.radius(certificate=True)
    tests = []
    for n in DIRECTIONS:
        F, u = field.ray(n)
        row = dict(direction=n.tolist(), kN=F)
        if validate:
            measured = burn(rig, q, u, n)
            row.update(
                measured=measured, velocity_error=abs(measured["along_m_s"] - 1000.0 * F / rig.mass)
            )
            if (
                max(
                    row["velocity_error"],
                    measured["transverse_m_s"],
                    measured["angle_deg"],
                    measured["rate_deg_s"],
                )
                > 1e-6
            ):
                raise AssertionError(row)
        tests.append(row)
    if min(r["kN"] for r in tests) < info["radius_kN"] - 1.0e-6:
        raise ArithmeticError("Insufficient force")
    return dict(
        key=rig.key,
        variant=rig.variant,
        pose=name,
        blocked=list(rig.blocked),
        q_deg=(q / D2R).tolist(),
        rays=tests,
        **info,
    )


def run(workers, power):
    chosen, summary = search(workers, power)
    print("search", summary, flush=True)
    rows = []
    for k, v in RIGS:
        rig = Vehicle(k, v)
        poses = {"ready": ready(), "omni": chosen}
        if k == "rx78" or v == "kit":
            axis = np.array(rig.ports[0]["axis"])
            poses["parallel"] = aligned(axis)
            poses["lift"] = aligned(axis, 42.0, 29.0) if k == "rx78" else aligned(axis, 25.0, 30.0)
        for name, q in poses.items():
            rows.append(trial(rig, q, name, validate=(name == "omni")))
            if name in ("ready", "omni"):
                rows.append(trial(Vehicle(k, v, SHOULDER), q, name))
    for row in rows:
        print(
            row["key"],
            row["variant"],
            row["pose"],
            bool(row["blocked"]),
            round(row["radius_kN"], 4),
            flush=True,
        )
    write(OUT / "authority.json", dict(search=summary, trials=rows))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument(
        "--power", type=int, default=10, help="Scrambled Sobol search size is 2^power plus ready"
    )
    args = ap.parse_args()
    run(args.workers, args.power)
