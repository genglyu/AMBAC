"""Stance choice vs distance for a two-burn, fixed-heading translation.

Commit to a posture before the direction is known. The controller knows which
valves are available before the first burn. A failure *in flight* is a
different control problem, treated in omni_feedback.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import pairwise

import numpy as np

from .experiment import save_csv
from .omni import READY_OPTIONS, move
from .omni_map import GUARD, MOUNT, STANCES, make, read_map
from .omni_study import diameter
from .origin_study import write_json
from .verniers import OUT


def probe(job):
    name, state = job
    mount = state
    rig, supply = make(mount)
    r = read_map(name, state)
    q = np.array(r["q"])
    g = rig.geometry(q, extra=GUARD)
    lp = g.allocator(supply)
    planes = r["force_planes"]
    inv, n = diameter(planes)
    k = np.sqrt(2 * rig.mass * 0.001 * inv)
    side = np.array([0.0, 1.0, 0.0])
    ky = np.sqrt(2 * rig.mass * 0.001 * (1 / lp.radial(side)[0] + 1 / lp.radial(-side)[0]))
    wait = (r["prep"] or {}).get("seconds", 0.0)
    time = wait + k * np.sqrt(0.2)
    zero = name not in READY_OPTIONS
    miss, err = [], []
    for sign in (1, -1):
        f = move(name, mount, sign * 0.2 * n, warm=zero)
        s = f.stats
        if not s["arrived"] or abs(s["total_s"] - time) > 1.0e-6:
            raise AssertionError(f"Inconsistent worst-direction schedule for {job}")
        miss.append(abs(s["total_s"] - time))
        err.append(s["hold_position_m"])
    return dict(
        stance=name,
        state=state,
        only_warm=zero,
        prep_s=wait,
        k=k,
        side_k=ky,
        x=n[0],
        y=n[1],
        z=n[2],
        push_kN=lp.radial(n)[0],
        brake_kN=lp.radial(-n)[0],
        worst_20cm_s=time,
        time_error_s=max(miss),
        hold_m=max(err),
    )


def switches(lines, upper=3.0):
    """Exact lower envelope of affine functions of sqrt(distance)."""
    knots = {0.0, np.sqrt(upper)}
    for a, b in lines.values():
        for c, d in lines.values():
            if abs(b - d) < 1.0e-10:
                continue
            y = (c - a) / (b - d)
            if 0.0 < y < np.sqrt(upper):
                knots.add(y)
    parts = []
    for l, r in pairwise(sorted(knots)):
        if r - l < 1.0e-12:
            continue
        m = (l + r) / 2
        best = min(lines, key=lambda n: lines[n][0] + lines[n][1] * m)
        if not parts or parts[-1]["stance"] != best:
            parts.append(
                dict(stance=best, lower_m=l**2, upper_m=r**2, prep_s=lines[best][0], k=lines[best][1])
            )
        else:
            parts[-1]["upper_m"] = r**2
    return parts


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8)
    args = p.parse_args()
    with ProcessPoolExecutor(args.workers) as pool:
        data = list(pool.map(probe, [(pose, state) for pose in STANCES for state in MOUNT]))
    save_csv(OUT / "stopping.csv", data)
    records = {(r["stance"], r["state"]): r for r in data}
    rows = []
    for ports, aa in [(x, [x]) for x in MOUNT] + [("either_loss", ["no_left", "no_right"])]:
        for kind in ("all", "side"):
            for warm in (False, True):
                lines = {}
                for name in STANCES if warm else READY_OPTIONS:
                    choices = [records[name, x] for x in aa]
                    k = max(c["k" if kind == "all" else "side_k"] for c in choices)
                    lines[name] = (0.0 if warm else choices[0]["prep_s"], k)
                result = switches(lines)
                rows.extend(dict(state=ports, direction=kind, warm=warm, **r) for r in result)
                if ports in ("arm", "either_loss"):
                    print(
                        ports,
                        kind,
                        warm,
                        [(r["stance"], round(r["lower_m"], 6)) for r in result],
                        flush=True,
                    )
    save_csv(OUT / "policy.csv", rows)
    write_json(
        OUT / "policy.json",
        dict(
            trials=2 * len(data),
            max_clock_error_s=max(r["time_error_s"] for r in data),
            max_position_error_m=max(r["hold_m"] for r in data),
            either_loss={
                n: max(records[n, fail]["k"] for fail in ("no_left", "no_right")) for n in STANCES
            },
            choices=rows,
        ),
    )


if __name__ == "__main__":
    main()
