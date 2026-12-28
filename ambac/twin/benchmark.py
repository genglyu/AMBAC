"""Held-out simulations and separate single-process latency measurements."""

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .clearance import audit
from .effort import Vehicle
from .flight import flight
from .pace import Timed
from .path import Path
from .slew import SCALE, Inverse, Stroke
from .strategy import COUNT, DIR, PREFERENCES, RIGS, STYLES, Planner, course, enumerate_styles, motion


def csvfile(name, rows):
    with open(DIR / (name + ".csv"), "w", encoding="utf-8", newline="") as f:
        t = csv.DictWriter(f, fieldnames=list(rows[0]))
        t.writeheader()
        t.writerows(rows)


@lru_cache(maxsize=8)
def vehicle(key, variant="native"):
    return Vehicle(key, variant)


@lru_cache(maxsize=2)
def inverse(key):
    return Inverse(vehicle(key))


@lru_cache(maxsize=1)
def planner():
    return Planner()


def summarize(rig, z, s):
    report = audit(rig.key, z["qpos"][:, 7:], z["u"] > 0.0)
    select = [
        "route_s",
        "total_s",
        "speed_m_s",
        "fuel_kg",
        "work_kJ",
        "torque_frac",
        "speed_frac",
        "jet_frac",
        "path_error_m",
        "path_error_deg",
        "hold_error_m",
        "hold_error_deg",
        "hold_rate_deg_s",
        "hold_speed_m_s",
        "joint_drift_deg",
        "reserve",
        "hold_pass",
        "P_error_Ns",
        "H_error_Nms",
        "energy_error_J",
    ]
    return dict(
        **{k: s[k] for k in select},
        clearance=report["passed"],
        passed=report["passed"] and s["hold_pass"],
    )


def check_slew(job):
    i, x, y = job
    vec = x * SCALE
    key = ("rx78", "zaku")[i % 2]
    inv = inverse(key)
    delta, info = inv.solve(vec)
    stroke = Stroke(inv.rig, inv.conn, delta, Rotation.from_rotvec(vec))
    z, s = flight(inv.rig, stroke, stroke.T, resolution=3, settle=0.0, passive=True)
    return dict(
        i=i,
        key=key,
        **dict(zip(["rx", "ry", "rz"], np.rad2deg(vec), strict=True)),
        raw_deg=info["before_deg"],
        corrected_deg=info["after_deg"],
        calls=info["evaluations"],
        label_cost=inv.objective(y + inv.K @ vec),
        cost=info["objective"],
        **summarize(inv.rig, z, s),
    )


def check_transfer(job):
    g, i, x, y, metrics = job
    rig = vehicle(*RIGS[g // 2])
    c = course(g, x)
    loss = PREFERENCES["fast"]
    scored = loss.score(metrics)
    j = int(np.argmin(scored))
    best = Timed(Path(rig.key, motion(c, j)), np.exp(y[j, :COUNT]))
    timed, info = planner().propose(rig, c, loss)
    result = []
    for tag, clock, selected in [("network", timed, info["index"]), ("search", best, j)]:
        z, s = flight(rig, clock, clock.seconds())
        result.append(
            dict(
                group=g,
                i=i,
                key=rig.key,
                variant=rig.variant,
                turns=c.turns,
                length=c.length,
                side=c.side,
                wave=c.wave,
                method=tag,
                style=STYLES[selected][0],
                score=loss.value(s["route_s"], s["fuel_kg"], s["work_kJ"]),
                grid_score=scored[selected],
                best_score=scored[j],
                default_score=scored[0],
                peak_prediction=info["peak_before"],
                **summarize(rig, z, s),
            )
        )
    return result


def jobs():
    with np.load(DIR / "teacher.npz") as f:
        X, Y, split, m = (f[k] for k in ["X", "Y", "split", "metrics"])
    with np.load(DIR / "slew_teacher.npz") as f:
        q, d, test = (f[k] for k in ["X", "Y", "split"])
    return (
        [(i, q[i], d[0, i]) for i in np.flatnonzero(test == 2)],
        [(g, i, X[i], Y[g, i], m[g, i]) for i in np.flatnonzero(split == 2) for g in range(len(Y))],
    )


def stats(x):
    v = np.asarray(x, float)
    return dict(
        mean=float(v.mean()),
        median=float(np.median(v)),
        max=float(v.max()),
        min=float(v.min()),
        p95=float(np.quantile(v, 0.95)),
    )


def aggregate(rows):
    return dict(
        cases=len(rows),
        passed=sum(int(x["passed"]) for x in rows),
        **{
            key: stats([x[key] for x in rows])
            for key in (
                "hold_error_deg",
                "hold_rate_deg_s",
                "hold_speed_m_s",
                "hold_error_m",
                "work_kJ",
                "fuel_kg",
                "torque_frac",
                "reserve",
                "path_error_m",
                "path_error_deg",
                "H_error_Nms",
            )
        },
    )


def trials(workers=14):
    a, b = jobs()
    with ProcessPoolExecutor(workers) as pool:
        small = list(pool.map(check_slew, a, chunksize=3))
        csvfile("slew_test", small)
        info = aggregate(small)
        info.update(
            raw_deg=stats([s["raw_deg"] for s in small]),
            residual_deg=stats([s["corrected_deg"] for s in small]),
            relative_objective=stats([s["cost"] / s["label_cost"] - 1 for s in small]),
            iterations=stats([s["calls"] for s in small]),
        )
        write(DIR / "slew_test.json", info)
        print("pure slew", info["passed"], "/", len(small), flush=True)
        large = []
        start = perf_counter()
        for j, out in enumerate(pool.map(check_transfer, b)):
            large.extend(out)
            if (j + 1) % 12 == 0:
                print(j + 1, len(b), round(perf_counter() - start, 2), flush=True)
                csvfile("transfer_test", large)
    csvfile("transfer_test", large)
    net, ref = large[::2], large[1::2]
    info = dict(
        network=aggregate(net),
        search=aggregate(ref),
        agreement=float(np.mean([x["style"] == y["style"] for x, y in zip(net, ref, strict=True)])),
        relative_loss=stats([x["score"] / y["score"] - 1 for x, y in zip(net, ref, strict=True)]),
        choice_penalty=stats([x["grid_score"] / x["best_score"] - 1 for x in net]),
        default_penalty=stats([x["default_score"] / x["best_score"] - 1 for x in net]),
    )
    write(DIR / "transfer_test.json", info)
    print(info["network"]["passed"], info["search"]["passed"], info["relative_loss"], flush=True)


def latency(n=4):
    """Wall time after warmup, alternating order, exact same constraints.
    Excludes load, rollout, clearance and file I/O for both planners.
    """
    a, b = jobs()
    inv = inverse("rx78")
    d = planner()
    for tag in ("learned", "sqp"):
        inv.solve(a[0][1] * SCALE, method=tag)
    rows = []
    for j, (i, x, _) in enumerate(a):
        v = SCALE * x
        row = dict(i=i)
        for tag in ("learned", "sqp") if j % 2 else ("sqp", "learned"):
            _, info = inv.solve(v, method=tag)
            row[tag + "_ms"] = info["solve_ms"]
            row[tag + "_raw_ms"] = info["guess_ms"]
        rows.append(row)
    csvfile("slew_latency", rows)
    slew = {k: stats([s[k] for s in rows]) for k in rows[0] if k != "i"}
    print("slew", slew["learned_ms"], slew["sqp_ms"], flush=True)
    loss = PREFERENCES["fast"]

    def search(rig, c):
        a, b = enumerate_styles(rig, c)
        i = int(np.argmin(loss.score(b)))
        return Timed(Path(rig.key, motion(c, i)), a[i])

    rig = vehicle(*RIGS[0])
    search(rig, course(0, b[0][2]))
    d.propose(rig, course(0, b[0][2]), loss)
    routes = []
    for j, (g, i, x, *_) in enumerate(b[: 6 * n]):
        rig = vehicle(*RIGS[g // 2])
        c = course(g, x)
        row = dict(group=g, i=i)
        for tag in np.roll(["network", "refine", "search"], j % 3):
            t = perf_counter()
            if tag == "search":
                clock = search(rig, c)
            else:
                clock, data = d.propose(rig, c, loss, refine=tag == "refine")
                if tag == "network":
                    row["estimate_ms"] = data["proposal_ms"]
            clock.seconds()
            row[tag + "_ms"] = 1000 * (perf_counter() - t)
        routes.append(row)
        if (j + 1) % 6 == 0:
            print(j + 1, len(b[: 6 * n]), flush=True)
    csvfile("transfer_latency", routes)
    transfer = {k: stats([s[k] for s in routes]) for k in routes[0] if k.endswith("_ms")}
    write(
        DIR / "latency.json",
        dict(
            slew=slew,
            transfer=transfer,
            stroke_cases=len(rows),
            transfer_cases=len(routes),
            speedup_slew=slew["sqp_ms"]["median"] / slew["learned_ms"]["median"],
            speedup_transfer=transfer["search_ms"]["median"] / transfer["network_ms"]["median"],
            speedup_refined=transfer["search_ms"]["median"] / transfer["refine_ms"]["median"],
        ),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=14)
    p.add_argument("--only", choices=("latency", "trials"))
    opts = p.parse_args()
    if opts.only != "latency":
        trials(opts.workers)
    if opts.only != "trials":
        latency()
