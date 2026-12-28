"""Reproducible four-way, rest-to-rest comparison for the H-12 reference.

The search space is the same for all four rankings. There is a time bound,
not a hidden time penalty. Every contender is flown with actual asymmetric
MJCF actuator ranges, including a free coast. No approximation of relative
joint effort using the largest actuator rating is allowed.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from .experiment import save_csv
from .flight import FlightController, fly
from .guidance import STRAIGHT, correct, seed
from .mission import Mission, Options, Weights
from .spatial import ZERO, Arc, Maneuver, integrate, model

GOAL = Rotation.from_euler("ZYX", [17, -21, 33], degrees=True)
DEADLINE = 18.0
HOLD = 2.0
FAST = Weights(0, 0, 1)
DUTIES = (0.25, 0.30, 0.35, 0.40, 0.425, 0.45, 0.475, 0.50)
# Shoulder / elbow / hip / knee. The first set uses the relative effort
# ratings in the RX-78 study URDF. All sets share the original sum of ratings.
PROFILES = {"graded": (680, 420, 950, 830), "equal": (1, 1, 1, 1), "distal": (600, 660, 850, 990)}
METRICS = {
    "time": "duration_s",
    "fuel": "propellant_kg",
    "load": "peak_utilization",
    "work": "positive_work_J",
}
DEFAULT_DIR = Path("results/film/experiment")


def ratings(profile="graded"):
    """Map by motor name so reordering joints cannot silently swap limits."""
    weights = dict(zip(("shoulder", "elbow", "hip", "knee"), PROFILES[profile], strict=True))
    m = model()
    raw = {a.name: weights[a.name.split("_")[0]] for a in (m.actuator(i) for i in range(m.nu))}
    return {name: v * 1_200_000 / sum(raw.values()) for name, v in raw.items()}


def setup(profile, refine=0):
    return Mission(GOAL, options=Options(weights=FAST, refine=refine), motor_caps=ratings(profile))


def minimax(m, keys, duty, mode, cycles=1, *, n=40, iterations=85):
    """Minimize a common upper bound on normalized peak torque or squared time.

    At unit period the scaled torque demand and thrust vary as 1/T²,
    rate as 1/T. For load minimization the entire 18 s is available.
    For dry flight enforce the three components of the rotation residual
    as equalities. For a powered turn solve for the pulse at each iterate.
    """
    dry = mode == "fuel"
    duration = DEADLINE / cycles
    target = Rotation.from_rotvec(m.relative.as_rotvec() / cycles)
    load = mode == "load"
    scale = 0.05 if load else 1.0

    @lru_cache(100)
    def sample(flat):
        k = np.vstack([np.reshape(flat, (2, 12)), STRAIGHT[2]])
        a = Arc(m.conn, k, n, duty)
        h = ZERO if dry else a.correction(target)
        tau, force, _ = a.effort(h, edges=True)
        torque = np.abs(tau.ravel()) / np.tile(m.ratings, len(tau)) / duration**2
        other = (
            np.r_[
                force.ravel() / m.options.pod_limit,
                (np.max(np.abs(a.v), axis=0) / np.deg2rad(m.options.rate)) ** 2,
            ]
            / duration**2
        )
        error = (target.inv() * integrate(a.geometric)).as_rotvec() if dry else None
        return torque, other, error

    def inequality(z):
        torque, other, _ = sample(tuple(z[:-1]))
        return np.r_[z[-1] - torque / scale, (0.985 if load else z[-1]) - other]

    cons = [dict(type="ineq", fun=inequality)]
    if dry:
        cons.append(dict(type="eq", fun=lambda z: sample(tuple(z[:-1]))[2]))
    x0 = keys[:2].ravel()
    tau, other, _ = sample(tuple(x0))
    opt = minimize(
        lambda z: z[-1],
        np.r_[x0, max(tau.max() / scale, other.max())],
        bounds=m.bounds(2) + [(0.00001, None)],
        method="SLSQP",
        constraints=cons,
        options=dict(maxiter=iterations, eps=1.0e-6, ftol=1.0e-8),
    )
    k = np.vstack([opt.x[:-1].reshape(2, 12), STRAIGHT[2]])
    if dry:
        k = correct(m.conn, k, target)
    return k, {"nit": int(opt.nit), "converged": bool(opt.success), "solver": str(opt.message)}


def optimize(args):
    profile, mode, duty, cycles, factor = args
    m = setup(profile)
    g = Rotation.from_rotvec(m.relative.as_rotvec() * factor / cycles)
    k = seed(g) if factor else STRAIGHT.copy()
    info = dict(profile=profile, objective=mode, duty=duty, cycles=cycles, seed=factor)
    try:
        k, res = minimax(m, k, duty, mode, cycles)
        info.update(res)
        if not m.safe(k):
            raise ValueError("interference")
        c = m.candidate(
            k, cycles, duty, "ambac" if mode == "fuel" else "hybrid", f"{mode}-{factor:g}", 640
        )
        info.update(floor_s=c.plan.duration)
        return c, info
    except (ValueError, np.linalg.LinAlgError) as e:
        info.update(rejection=str(e))
        return None, info


def polish(args):
    profile, c = args
    m = setup(profile, 64)
    m.polish(c)
    return m.candidates


def proposals(profile, pool):
    m = setup(profile, 36)
    initial = m.search()
    trials = [(profile, "load", d, 1, 0.0) for d in DUTIES]
    trials.extend((profile, "load", 0.5, 1, f) for f in (0.25, 0.7))
    trials.extend(
        (profile, "time", d, 1, f) for d in (0.3, 0.4, 0.45, 0.475, 0.5) for f in (0.0, 0.45, 0.9)
    )
    trials.extend((profile, "fuel", 0.5, c, f) for c in (1, 2) for f in (0.5, 1.0, 1.35))
    alternatives = list(pool.map(optimize, trials))
    refined = pool.map(polish, [(profile, c) for c in initial if c.source == "network+pods"])
    for c in initial:
        yield c, dict(objective="baseline", source=c.source)
    for family in refined:
        for c in family:
            yield c, dict(objective="local", source=c.source)
    yield from alternatives


def compare(rows):
    """Pick among feasible forward integrations. Resolve zero work ties by time."""
    if not rows:
        raise ValueError("No verified flight meets the common deadline")
    best = {}
    for key, column in METRICS.items():

        def score(r, col=column):
            value = r[col]
            if col == "positive_work_J" and value <= 1.0e-3:
                value = 0.0
            return value, r["duration_s"], r["propellant_kg"], r["id"]

        best[key] = min(rows, key=score)
    return best


def measure(profile, plan, steps):
    cfg = ratings(profile)
    plant = model()
    names = [plant.actuator(i).name for i in range(plant.nu)]
    caps = np.array([cfg[name] for name in names])
    # FlightController reads these ranges for work accounting at every stage.
    plant.actuator_ctrlrange[:] = np.column_stack([-caps, caps])
    ctrl = FlightController(plant, plan, steps * plan.cycles)
    run = fly(plan, cap=caps, steps=steps, dwell=HOLD, controller=ctrl, plant=plant)
    ratio = ctrl.peak_request / caps
    assert ratio.max() <= 1.00000001 and run.plan.closed
    assert run.stats["duration_s"] <= DEADLINE + 1.0e-8
    stats = dict(run.stats)
    stats.update(
        peak_utilization=float(ratio.max()),
        limiting_motor=names[ratio.argmax()],
        heaviest_motor=names[ctrl.peak_request.argmax()],
    )
    for name, demand in zip(names, ctrl.peak_request, strict=True):
        stats[name + "_Nm"] = float(demand)
    return run, stats


def evaluate(args):
    profile, p, steps = args
    try:
        return measure(profile, p, steps)[1]
    except AssertionError as e:
        return {"rejection": str(e)}


def run(profile, folder, pool, library):
    out = folder / profile
    out.mkdir(parents=True, exist_ok=True)
    log = []
    flights = {}
    seen = set()
    m = setup(profile)
    for origin, candidate, source in library:
        info = dict(source_profile=origin, **source)
        log.append(info)
        if candidate is None:
            continue
        p = candidate.plan
        key = tuple(np.r_[p.cycles, p.duty, p.keys].round(9))
        if key in seen:
            info.update(rejection="duplicate")
            continue
        seen.add(key)
        c = m.dense(candidate)
        p = c.plan
        info.update(floor_s=p.duration, index=len(seen))
        if p.duration > DEADLINE:
            info.update(rejection="deadline")
            continue
        for timing, t in [("fast", p.duration), ("full", DEADLINE)]:
            name = f"{len(seen):03d}-{timing}"
            flights[name] = (replace(p, name=name, duration=t), c.kind, c.source)

    def check(ids, steps):
        costs = pool.map(evaluate, [(profile, flights[name][0], steps) for name in ids])
        valid = []
        for name, row in zip(ids, costs, strict=True):
            p, kind, source = flights[name]
            if "rejection" in row:
                log.append({"id": name, "steps": steps, **row})
                continue
            valid.append(dict(id=name, kind=kind, source=source, cycles=p.cycles, duty=p.duty, **row))
        return valid

    verified = check(list(flights), 800)
    save_csv(out / "screen.csv", verified)
    ids = {r["id"].split("-")[0] for r in compare(verified).values()}
    for column in METRICS.values():
        ids.update(r["id"][:3] for r in sorted(verified, key=lambda x: x[column])[:3])
    finalists = check([x for x in flights if x[:3] in ids], 3200)
    wins = compare(finalists)
    save_csv(out / "finalists.csv", finalists)
    records = []
    for priority, row in wins.items():
        plan = flights[row["id"]][0]
        shot, s = measure(profile, plan, 6400)
        full = next(r for r in finalists if r["id"] == row["id"][:3] + "-full")
        assert abs(s["peak_utilization"] - row["peak_utilization"]) < 0.0001
        assert abs(s["positive_work_J"] - row["positive_work_J"]) < max(
            0.01, s["positive_work_J"] * 0.0001
        )
        rec = dict(
            priority=priority,
            id=row["id"],
            kind=row["kind"],
            source=row["source"],
            cycles=plan.cycles,
            duty=plan.duty,
            **s,
            at_deadline_load=full["peak_utilization"],
            at_deadline_work_J=full["positive_work_J"],
            at_deadline_fuel_kg=full["propellant_kg"],
        )
        np.savez_compressed(out / (priority + ".npz"), **shot.data)
        records.append(rec)
        print(
            profile,
            priority,
            row["id"],
            plan.duration,
            s["propellant_kg"],
            s["peak_utilization"],
            s["limiting_motor"],
            s["positive_work_J"],
            flush=True,
        )
    save_csv(out / "winners.csv", records)
    (out / "experiment.json").write_text(
        json.dumps(
            dict(
                goal_zyx_deg=[17, -21, 33],
                deadline_s=DEADLINE,
                dwell_s=HOLD,
                profile=profile,
                ratings_Nm=ratings(profile),
                screen_count=len(verified),
                attempts=log,
                winners=records,
                plans={k: asdict(flights[v["id"]][0]) for k, v in wins.items()},
            ),
            indent=2,
            allow_nan=False,
        )
        + "\n"
    )
    return records


def replay(folder):
    """Reproduce published champions from exact control points without optimization."""
    data = json.loads((folder / "experiment.json").read_text())
    if data["ratings_Nm"] != ratings(data["profile"]):
        raise ValueError("Motor ratings changed")
    for row in data["winners"]:
        name = row["priority"]
        result, stats = measure(data["profile"], Maneuver(**data["plans"][name]), 6400)
        for column in METRICS.values():
            np.testing.assert_allclose(stats[column], row[column], atol=1e-5, rtol=1e-6)
        np.savez_compressed(folder / (name + ".npz"), **result.data)
        print("verified", name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=DEFAULT_DIR)
    parser.add_argument("--profiles", nargs="+", choices=list(PROFILES), default=list(PROFILES))
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--replay", action="store_true")
    args = parser.parse_args()
    with ProcessPoolExecutor(args.workers) as pool:
        # Re-evaluate the SAME pool of shape paths under each hardware assumption.
        library = []
        if not args.replay:
            for origin in PROFILES:
                library.extend((origin, c, info) for c, info in proposals(origin, pool))
                print("shapes", origin, len(library), flush=True)
        for name in args.profiles:
            if args.replay:
                replay(args.out / name)
            else:
                run(name, args.out, pool, library)
