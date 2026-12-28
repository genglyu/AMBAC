"""Does leaving the arms out still permit the next 1-degree command?

Each branch inherits the *actual* end of a 30-degree profile including its
2-second coast, with no resetting of base pose, joints, or residual velocity.
The two integration resolutions share that same checkpoint. No extra RCS.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import copy
from functools import lru_cache

import numpy as np
from scipy.spatial.transform import Rotation

from .authority import DIRECTIONS
from .build import write
from .common import D2R
from .design import FOLDER as PROFILES
from .flight import flight
from .mobility import table
from .morph_loop import SEEDS, solve
from .profile_attitude import NAMES, frequency
from .profile_study import configure
from .slew import CAP, Inverse, Stroke, timing

OUT = PROFILES / "follow_on"


@lru_cache(maxsize=12)
def checkpoint(key, mode):
    if mode not in ("open", "closed"):
        raise ValueError(mode)
    path = PROFILES / "attitude" / "records" / f"{key}_slew_combined_{mode}.npz"
    with np.load(path) as z:
        pos, vel = z["qpos"][-1], z["qvel"][-1]
        assert np.max(abs(vel)) < 1e-5 and not z["u"][-1].any()
    p, _, base, _ = configure(key, 1.0)
    q = pos[7:]
    cap = CAP if len(q) == 20 else np.full(len(q), 75 * D2R)
    inv = Inverse(base.rig, learned=False, q0=q, cap=cap)
    return p, inv, pos, vel


def stroke_options(p, inv, vector):
    """Prefer the direct path. Keep loop alternatives when it is obstructed."""
    q = inv.q0

    def direct(ik):
        delta = ik.optimize(vector, n=12)[0]
        delta = ik.correct(vector, delta, n=64)[0]
        p.clearance(q + np.linspace(0, 1, 151)[:, None] * delta)
        return np.array([delta])

    try:
        yield "direct", -1, direct(inv)
    except ArithmeticError:
        pass
    # Same compact-arm guard as the original 1-degree test, applied in
    # absolute joint coordinates and never moving the starting posture.
    if p.name == "oggo" and p.mode == "nominal":
        guard = copy(inv)
        guard.lo, guard.hi = inv.lo.copy(), inv.hi.copy()
        a, b = [0, 3], [2, 5]
        guard.hi[a] = np.minimum(guard.hi[a], np.maximum(0, 1.4 * D2R - q[a]))
        guard.lo[b] = np.maximum(guard.lo[b], np.minimum(0, -0.2 * D2R - q[b]))
        try:
            yield "bounded", -1, direct(guard)
        except ArithmeticError:
            pass
    choices = []
    for tail in (True, False):
        for seed in range(len(SEEDS)):
            try:
                keys, poses = solve(inv, vector, seed, tail, preserve_start=True)
                p.clearance(poses)
                duration = timing(inv.rig, inv.conn, keys, q)
                travel = np.linalg.norm(np.diff(poses, axis=0), axis=1).sum()
                choices.append((duration, travel, "loop_tail" if tail else "closed", seed, keys))
            except ArithmeticError:
                continue
    for _, _, path, seed, keys in sorted(choices, key=lambda item: item[:2]):
        yield path, seed, keys

    if p.name == "oggo" and p.mode == "nominal":
        # Apply the direct-stroke guard throughout a non-reciprocal loop.
        # This fallback is evaluated only after the unguarded candidates fail.
        lo, hi = (v.copy() for v in inv.rig.range)
        hi[[0, 3]] = 1.4 * D2R
        lo[[2, 5]] = -0.2 * D2R
        choices = []
        for seed in range(len(SEEDS)):
            try:
                keys, poses = solve(inv, vector, seed, True, preserve_start=True, corridor=(lo, hi))
                p.clearance(poses)
                choices.append((timing(inv.rig, inv.conn, keys, q), seed, keys))
            except ArithmeticError:
                continue
        for _, seed, keys in sorted(choices):
            yield "guarded_tail", seed, keys


def branch(job, *, save=True):
    key, mode, index = job
    p, inv, pos, vel = checkpoint(key, mode)
    vector = DIRECTIONS[index] * D2R
    start = Rotation.from_quat(pos[3:7], scalar_first=True)
    goal = Rotation.from_rotvec(vector)
    stem = f"{key}_{mode}_{index:02}"
    res = frequency(key, mode)

    def preload(_model, data):
        data.qpos[:] = pos
        data.qvel[:] = vel

    row = dict(id=stem, key=key, first=mode, index=index, axis=DIRECTIONS[index].tolist())
    attempts = 0
    for path, seed, keys in stroke_options(p, inv, vector):
        attempts += 1
        plan = Stroke(inv.rig, inv.conn, keys, goal, start=start, q0=pos[7:])
        checks = []
        for resolution in (res, 2 * res):
            z, stats = flight(
                inv.rig, plan, plan.T, preload=preload, resolution=resolution, passive=True, settle=0
            )
            if (
                z["u"].any()
                or not np.array_equal(z["qpos"][0], pos)
                or not np.array_equal(z["qvel"][0], vel)
            ):
                raise AssertionError(stem)
            try:
                gap = p.clearance(z["qpos"][:, 7:])
            except ArithmeticError:
                break
            if (
                not stats["hold_pass"]
                or stats["P_error_Ns"] > 0.002
                or stats["H_error_Nms"] > 0.002
                or stats["reserve"] < 0.09999
            ):
                break
            checks.append(
                dict(
                    resolution=resolution,
                    clearance_m=gap,
                    **{
                        k: stats[k]
                        for k in (
                            "total_s",
                            "drift_s",
                            "fuel_kg",
                            "work_kJ",
                            "reserve",
                            "peak_power_kW",
                            "torque_frac",
                            "speed_frac",
                            "hold_error_deg",
                            "hold_rate_deg_s",
                            "joint_drift_deg",
                            "hold_error_m",
                            "hold_speed_m_s",
                            "P_error_Ns",
                            "H_error_Nms",
                            "energy_error_J",
                        )
                    },
                )
            )
            if resolution == res:
                series = {
                    k: z[k][::res].copy()
                    for k in ("t", "qpos", "qvel", "com", "velocity", "tau", "u", "integrals")
                }
        if len(checks) == 2:
            if save:
                np.savez_compressed(OUT / "records" / (stem + ".npz"), **series)
            return dict(
                **row,
                passed=True,
                path=path,
                seed=seed,
                simulated=attempts,
                **checks[0],
                refined=checks[1],
                keys_rad=keys.tolist(),
            )
    return dict(**row, passed=False, path="unresolved", simulated=attempts)


def summarize(rows):
    summary = {}
    for key in NAMES:
        summary[key] = {}
        for first in ("closed", "open"):
            group = [r for r in rows if r["key"] == key and r["first"] == first]
            if sorted(r["index"] for r in group) != list(range(26)):
                raise AssertionError((key, first))
            good = [r for r in group if r["passed"]]
            a = np.array([r["total_s"] for r in good])
            summary[key][first] = dict(
                verified=len(good),
                paths={
                    s: sum(r["path"] == s for r in group)
                    for s in ("direct", "bounded", "loop_tail", "closed", "guarded_tail", "unresolved")
                },
                unresolved=[r["index"] for r in group if not r["passed"]],
                median_s=float(np.median(a)) if good else None,
                slowest_s=float(max(a)) if good else None,
                median_work_kJ=float(np.median([r["work_kJ"] for r in good])) if good else None,
                min_margin=min((r["reserve"] for r in good), default=None),
                max_error_deg=max(
                    (max(r["hold_error_deg"], r["refined"]["hold_error_deg"]) for r in good),
                    default=None,
                ),
            )
    return summary


def run(workers=6):
    (OUT / "records").mkdir(exist_ok=True, parents=True)
    jobs = [(k, first, i) for k in NAMES for first in ("closed", "open") for i in range(26)]
    with ProcessPoolExecutor(workers) as pool:
        rows = []
        for n, row in enumerate(pool.map(branch, jobs), start=1):
            rows.append(row)
            if n % 26 == 0:
                print(n, row["key"], row["first"], sum(r["passed"] for r in rows[-26:]), flush=True)
    write(OUT / "rows.json", rows)
    write(OUT / "summary.json", summarize(rows))
    table(
        OUT / "rows.csv",
        rows,
        keys=[k for k in next(r for r in rows if r["passed"]) if k not in ("refined", "keys_rad")],
    )
    table(OUT / "refined.csv", [dict(id=r["id"], **r["refined"]) for r in rows if r["passed"]])


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=6)
    run(cli.parse_args().workers)
