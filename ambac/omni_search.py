"""Joint-wrench stance search with a reserve for loss of BOTH shoulder ports."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .omni_coupled import envelope
from .origin_study import write_json
from .stance import BUFFER, system, trial
from .verniers import OUT, Supply


def candidate(request):
    v = trial(request, degrees=7.0, estimate_time=True)
    if v is None or v["force_kN"] < 1.38 or v["moment_kNm"] < 5.8:
        return None
    r, _ = system()
    g = r.geometry(np.asarray(v["pose"]), degrees=7.0, extra=BUFFER)
    if not g.clear[[2, 3, 8, 9]].all():
        return None
    reserve = envelope(g.allocator(Supply(shoulder=0.0)), test=False)
    fallback = 1.0 / np.max(np.array(reserve["lines"]) @ np.array([1.0, 3.0]))
    if fallback < 0.92:
        return None
    intact = envelope(g.allocator(), test=False)
    gamma = intact["gamma"]
    v.update(
        gamma=gamma,
        fallback=fallback,
        grade=min(gamma, fallback)
        + 0.08 * gamma
        + 0.12 * fallback
        - 0.008 * v["prep"]
        - 0.00012 * v["work"],
    )
    return v


def seeds():
    pool = []
    for file in sorted((OUT / "search").glob("wide_*.json")):
        pool.extend(json.loads(file.read_text())["accepted"])
    best = []
    for item in sorted(
        pool,
        key=lambda x: (
            min(x["force_kN"], x["moment_kNm"] / 4.6)
            + 0.1 * x["force_kN"]
            + 0.01 * x["moment_kNm"]
            - 0.02 * x["prep"]
        ),
        reverse=True,
    ):
        q = np.array(item["wish"])
        if item["jets"] >= 20 and all(np.linalg.norm(q - r) > 0.17 for r in best):
            best.append(q)
        if len(best) >= 100:
            break
    return best


def tangent(v):
    """Local worst-load linear program. Recheck trial steps with actual hulls.

    On a normalized active facet y.Wu = 1, W u = gamma*w. The LP value's
    directional derivative along dW is gamma*(y.dW.u). The gradients only
    propose movements. They never replace the nonlinear envelope calculation.
    """
    from scipy.optimize import linprog

    from .omni_coupled import hull
    from .stance import RESERVE, Neutral
    from .verniers import lengths

    rig, c = system()
    wish = np.array(v["wish"])
    q = np.array(v["pose"])
    geo = rig.geometry(q, degrees=7.0, extra=BUFFER)
    W = np.vstack([geo.force, geo.moment])
    H, Wq, clearance = [], [], []
    edges = geo.clear[:, None] & (geo.clearance < 0.21)
    gaps = geo.clearance[edges]
    for direction in 1.0e-5 * np.eye(20):
        x = Neutral(c, wish + direction).rough()[-1]
        a = rig.geometry(x, degrees=7.0, extra=BUFFER)
        clearance.append((a.clearance[edges] - gaps) / 1.0e-5)
        H.append((x - q) / 1.0e-5)
        Wq.append((np.vstack([a.force, a.moment]) - W) / 1.0e-5)
    H = np.array(H).T
    rows = []
    rhs = []
    for M, lp in [(5.0, geo.allocator()), (3.0, geo.allocator(Supply(shoulder=0.0)))]:
        Y, _ = hull(lp)
        scales = 1.0 / (lengths(Y[:, :3]) + M * lengths(Y[:, 3:]))
        for i in np.argsort(scales)[:32]:
            n = Y[i]
            goal = np.r_[n[:3] / max(1.0e-8, lengths(n[:3])), M * n[3:] / max(1.0e-8, lengths(n[3:]))]
            value, u = lp.solve(goal, maximum=True)
            dual = Y[(Y @ goal).argmax()]
            derivative = (np.array(Wq) @ u) @ dual * value
            rows.append(np.r_[-derivative, 1.0])
            rhs.append(value)
    lo, hi = rig.m.jnt_range[1:].T
    span = (hi - lo) * (RESERVE + 0.0001)
    mat = np.vstack([rows, np.pad(np.vstack([H, -H, -np.asarray(clearance).T]), ((0, 0), (0, 1)))])
    limits = np.r_[rhs, hi - span - q, q - lo - span, gaps - 0.002]
    moves = []
    for size in (3.0, 1.3, 0.6, 0.25, 0.1):
        rad = np.deg2rad(size)
        res = linprog(np.r_[np.zeros(20), -1.0], mat, limits, bounds=[(-rad, rad)] * 20 + [(0, None)])
        if res.success:
            moves.append(wish + res.x[:20])
    return moves


def polish(workers=10):
    folder = OUT / "search"
    initial = json.loads((folder / "coupled.json").read_text())
    lead = initial["mixed"][0]
    path = []

    def key(item):
        return min(item["gamma"], item["fallback"]) - 0.001 * item["prep"]

    with ProcessPoolExecutor(workers) as pool:
        for _ in range(9):
            batch = tangent(lead)
            checks = [r for r in pool.map(candidate, batch) if r]
            path.append(dict(tried=len(batch), accepted=checks))
            new = max([lead, *checks], key=key)
            if new is lead:
                break
            lead = new
            print("refined", lead["gamma"], lead["fallback"], lead["prep"], lead["work"], flush=True)
    write_json(folder / "refined.json", dict(mixed=[lead], path=path))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=10)
    p.add_argument("--refine", action="store_true")
    args = p.parse_args()
    if args.refine:
        polish(args.workers)
        return
    rng = np.random.default_rng(243234)
    wanted = seeds()
    data = []
    tried = 0
    with ProcessPoolExecutor(args.workers) as pool:
        for i, width in enumerate([7.0, 4.0, 2.0, 1.0, 0.5, 0.25, 0.0]):
            tried += len(wanted)
            complete = [v for v in pool.map(candidate, wanted) if v]
            data.extend(complete)
            head = sorted(data, key=lambda v: -v["grade"])[:10]
            lead = head[0]
            write_json(OUT / "search" / f"coupled_{i}.json", dict(tried=tried, accepted=complete))
            write_json(
                OUT / "search" / "coupled.json", dict(mixed=head, tried=tried, survivors=len(data))
            )
            print(
                i,
                len(data),
                tried,
                *[
                    round(lead[k], 4)
                    for k in ("gamma", "fallback", "force_kN", "moment_kNm", "prep", "work")
                ],
                flush=True,
            )
            if not width:
                break
            wanted = []
            for _ in range(80):
                base = np.array(head[int(rng.random() ** 2 * len(head))]["wish"])
                perturb = rng.normal(size=20) * np.deg2rad(width)
                perturb[rng.random(20) < rng.uniform(0.1, 0.85)] = 0.0
                if not perturb.any():
                    perturb[rng.integers(20)] = np.deg2rad(width)
                wanted.append(base + perturb)


if __name__ == "__main__":
    main()
