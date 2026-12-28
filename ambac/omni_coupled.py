"""Guaranteed simultaneous translation and rotation at rest.

For the 1 kN feeds / 4 kN total setup the valve polytope is the convex
hull of binary schedules (partition capacities plus an overall count).
Enumerate these vertices and map them to a six-dimensional wrench hull.
A facet a.F + b.M <= c permits every translation in a radius-f ball and
every moment in a radius-m ball at once iff |a| f + |b| m <= c.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product

import numpy as np
from scipy.spatial import ConvexHull

from .experiment import save_csv
from .omni_map import GUARD, MOUNT, STANCES, make, read_map, stance
from .origin_study import write_json
from .soles import CAP
from .verniers import OUT, lengths, unit

LEVER = 5.0


def hull(lp):
    """Return facet rows [a,b] normalized to c=1, plus binary vertex count."""
    # These hypotheses imply every binary schedule respecting feed caps is
    # feasible for the joint motors. No motor limit is dropped on faith.
    groups = lp.geom.bank.groups[lp.ids]
    if lp.supply.total != 4 or set(lp.supply.caps()) - {0.0, 1.0} or abs(lp.Q).max() * 4 >= CAP / 1000:
        raise ValueError("Expected the nominal valve and hold limits")
    choices = [np.r_[-1, np.flatnonzero(groups == i)] for i in range(6)]
    schedules = np.array(list(product(*choices)), int)
    schedules = schedules[(schedules >= 0).sum(1) <= 4]
    W = lp.W.T.copy()
    W[:, 3:] /= LEVER
    vertices = np.vstack([W, np.zeros(6)])[schedules].sum(1)
    idx = np.unique(vertices.round(11), axis=0, return_index=True)[1]
    poly = ConvexHull(vertices[idx], qhull_options="Qx Q12")
    if poly.equations[:, -1].max() >= -1.0e-9:
        raise ValueError("No full six-axis neighborhood")
    # Keep unrounded normals. Recover each offset with the *independent*
    # support formula: select up to four positive maxima over the six feeds.
    ix = np.unique(poly.equations.round(9), axis=0, return_index=True)[1]
    planes = poly.equations[ix]
    marks = planes[:, :6] @ W.T
    best = np.stack(
        [np.maximum(0.0, np.max(marks[:, groups == i], axis=1, initial=0.0)) for i in range(6)]
    )
    support = np.sort(best, axis=0)[-4:].sum(0)
    if abs(support + planes[:, 6]).max() > 2.0e-7:
        raise ArithmeticError("Facet differs from the exact valve support")
    rays = planes[:, :6] / support[:, None]
    rays[:, 3:] /= LEVER
    return rays, len(schedules)


def trim_lines(norms):
    """Non-dominated convex-hull vertices suffice for nonnegative radii."""
    choices = ConvexHull(norms).vertices
    stack = []
    best_b = -np.inf
    for i in sorted(choices, key=lambda i: (-norms[i, 0], -norms[i, 1])):
        if norms[i, 1] > best_b + 1.0e-10:
            best_b = norms[i, 1]
            stack.append(i)
    return np.asarray(stack)


def reserve(lines, moment=0.0):
    """Largest isotropic force radius with guaranteed moment ball, or None."""
    a, b = np.asarray(lines).T
    if moment < 0.0 or max(b) * moment > 1.0 + 1.0e-8:
        return None
    return float(max(0.0, np.min((1.0 - b[a > 1.0e-9] * moment) / a[a > 1.0e-9])))


def frontier(lines):
    a, b = lines.T
    knots = [0.0, 1 / b.max()]
    for i in range(len(a)):
        for j in range(i):
            d = b[i] * a[j] - b[j] * a[i]
            if abs(d) < 1.0e-12:
                continue
            t = (a[j] - a[i]) / d
            if (
                1.0e-7 < t < 1.0 / b.max() - 1.0e-7
                and abs(a[i] * reserve(lines, t) + b[i] * t - 1.0) < 1.0e-7
            ):
                knots.append(t)
    out = []
    for m in sorted(knots):
        if not out or m - out[-1][0] > 1.0e-7:
            out.append([float(m), reserve(lines, m)])
    return out


def envelope(lp, *, test=True):
    rays, count = hull(lp)
    norms = np.column_stack([lengths(rays[:, :3]), lengths(rays[:, 3:])])
    ix = trim_lines(norms)
    lines = norms[ix]
    pts = frontier(lines)
    # Verify the reduction over a fine grid including all slope changes.
    for t in [*np.linspace(0.0, pts[-1][0], 51), *[p[0] for p in pts]]:
        m = reserve(norms, t)
        if m is None or abs(m - reserve(lines, t)) > 1.0e-6:
            raise ArithmeticError("Invalid reduction")
    rF = reserve(lines)
    rM = 1.0 / lines[:, 1].max()
    gamma = 1.0 / np.max(lines[:, 0] + LEVER * lines[:, 1])
    error = 0.0
    if test:
        rng = np.random.default_rng(8961)
        # At a limiting face, aligned force & moment attain the envelope.
        # Check the corresponding six simultaneous demands by direct LP.
        directions = []
        for t in [
            *np.linspace(0.001, rM - 0.001, 9),
            *[(p[0] + q[0]) * 0.5 for p, q in zip(pts[:-1], pts[1:], strict=True)],
        ]:
            f = reserve(lines, t)
            face = ix[(lines @ np.array([f, t])).argmax()]
            u = rays[face]
            F = unit(u[:3]) * f if lengths(u[:3]) > 1.0e-9 else np.zeros(3)
            M = unit(u[3:]) * t if lengths(u[3:]) > 1.0e-9 else np.zeros(3)
            directions.append(np.r_[F, M])
        directions.extend(rng.normal(size=(24, 6)) * np.array([1, 1, 1, 5, 5, 5]))
        for w in directions:
            actual = lp.solve(w, maximum=True)[0]
            error = max(error, abs(actual - 1 / np.max(rays @ w)))
        if error > 1.0e-5:
            raise ArithmeticError("Joint limit LP does not agree with hull")
    return dict(
        binary=count,
        facets=len(rays),
        lines=lines.tolist(),
        frontier=pts,
        rF=rF,
        rM=rM,
        gamma=gamma,
        check_error=error,
    )


def evaluate(job):
    name, config = job
    rig, supply = make(config)
    q, _ = stance(rig, name)
    result = envelope(rig.geometry(q, extra=GUARD).allocator(supply))
    if config in MOUNT:
        other = read_map(name, config)
        if max(abs(result[k] - other[k]) for k in ("rF", "rM")) > 2.0e-6:
            raise ArithmeticError("Independent 3D radii do not match the 6D hull")
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8)
    args = p.parse_args()
    jobs = [(n, k) for n in STANCES for k in MOUNT]
    with ProcessPoolExecutor(args.workers) as pool:
        results = list(pool.map(evaluate, jobs))
    write_json(OUT / "coupled.json", {n + "_" + k: d for (n, k), d in zip(jobs, results, strict=True)})
    lines = []
    for (n, k), d in zip(jobs, results, strict=True):
        r = d["lines"]
        row = dict(
            stance=n,
            mount=k,
            schedules=d["binary"],
            facets=d["facets"],
            check_error=d["check_error"],
            pure_force_kN=d["rF"],
            pure_moment_kNm=d["rM"],
            simultaneous_scale=d["gamma"],
            **{f"F_at_{t}kNm": reserve(r, t) for t in (1, 2, 3, 4, 5, 6, 7)},
        )
        lines.append(row)
        if k == "arm":
            print(n, *(row[f"F_at_{t}kNm"] for t in (1, 3, 5)), d["gamma"], flush=True)
    save_csv(OUT / "coupled.csv", lines)
    special = {}
    for config in ("arm", "off", "no_left", "no_right"):
        rig, supply = make(config)
        q, _ = stance(rig, "mixed")
        special[config] = envelope(rig.geometry(q, extra=0.025, degrees=7.0).allocator(supply))
    write_json(OUT / "wide_combined.json", special)


if __name__ == "__main__":
    main()
