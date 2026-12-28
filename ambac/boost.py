"""Angle, posture, impulse economy and preparation delay for plantar propulsion."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .experiment import save_csv
from .origin import GENERATOR
from .origin_controls import DEST
from .origin_study import write_json
from .simulate import clearance
from .soles import BUDGET, CAP, HOME, LEVEL, Rig, fly, xml

OUT = DEST / "boost"
PITCHES = (0, 10, 20, 30, 40, 50, 55, 60, 65, 70, 75, 80, 85, 90)
EXPLORE = ("aligned", "free")
TARGET_DV = 5.0


def specifications():
    specs = {}
    for k in (30, 90):
        specs[f"main{k}"] = (k, "main", 1.0e6, None, 0.0)
        specs[f"raw{k}"] = (k, "raw", 1.0e6, None, 0.0)
        specs[f"fixed{k}"] = (k, "fixed", CAP, None, 0.0)
        specs[f"locked{k}"] = (k, "lock", CAP, None, 0.0)
    specs["blind30"] = (30, "blind", 1.0e6, None, 0.0)
    for k in PITCHES:
        for v in EXPLORE:
            specs[f"{v}{k}"] = (k, v, CAP, None, 0.0)
    specs["free60"] = (60, "free", CAP, "aligned60", 0.0)
    specs["quick30"] = (30, "free", CAP, "free30", 0.4)
    specs["early30"] = (30, "aligned", CAP, "aligned30", 0.4)
    specs["quick90"] = (90, "free", CAP, "free90", 0.4)
    specs["full90"] = (90, "full", CAP, "quick90", 0.5)
    specs["mid90"] = (90, "free", CAP, "quick90", 0.25)
    specs["near90"] = (90, "free", CAP, "quick90", 0.17)
    specs["high_seed"] = (90, "aligned", 1.0e6, None, 0.0)
    specs["high90"] = (90, "full", 1.0e6, "high_seed", 0.25)
    specs["limited90"] = (90, "timed", 1.0e6, "high90", 0.0)
    return specs


SPECS = specifications()
VISIBLE = (
    "raw30",
    "blind30",
    "aligned30",
    "free30",
    "early30",
    "quick30",
    "aligned50",
    "free50",
    "aligned80",
    "main90",
    "raw90",
    "fixed90",
    "locked90",
    "quick90",
    "mid90",
    "near90",
    "full90",
    "aligned90",
    "high90",
    "limited90",
)


def get(name):
    a = json.loads((OUT / (name + ".json")).read_text())
    return np.array(a["pose_rad"]), np.array(a["levels"])


def solve(r, v, cap, parent, delay):
    if v == "main":
        return HOME, np.array([1.0, 1.0, 0.0, 0.0])
    if v == "raw":
        return HOME, LEVEL
    if v == "blind":
        return r.parallel(HOME), LEVEL
    if v == "timed":
        return get(parent)
    if parent:
        q, u = get(parent)
        if not delay:
            return r.tune(parallel=False, cap=cap, seed=q, seed_levels=u, iterations=146, penalty=0.018)
        return r.tune(
            parallel=v != "free",
            full=v == "full",
            cap=cap,
            seed=q,
            reserve=0.08,
            rate=360.0 if cap > CAP else 90.0,
            delay=delay,
            seed_levels=u,
            iterations=180 if parent == "quick90" else 125,
        )
    base = r.pitch in (30, 90) or (r.pitch == 60 and v == "aligned")
    return r.tune(
        parallel=v == "aligned",
        cap=cap,
        lock_legs=v == "fixed",
        lock_ankles=v == "lock",
        aim_samples=40 if base else 60,
        iterations=160 if base else 210,
    )


def record_runs(name, runs, hold, trim):
    data = {}
    for i, run in enumerate(runs):
        a = run.data
        idx = np.unique(np.rint(np.linspace(0, len(a["t"]) - 1, 241)).astype(int))
        for key in (
            "t",
            "qpos",
            "qvel",
            "integral",
            "power",
            "H",
            "jet_force",
            "jet_position",
            "com",
            "com_vel",
            "tau",
        ):
            data[f"{i}_{key}"] = a[key][idx]
    if trim:
        data["hold"] = hold
    np.savez_compressed(OUT / (name + ".npz"), **data)


def evaluate(job):
    name, replay = job
    angle, v, cap, parent, delay = SPECS[name]
    r = Rig(angle)
    trim = v not in ("raw", "blind", "main")
    speed = 360.0 if cap > CAP else 90.0
    limit = GENERATOR if v == "timed" else None
    q, u = get(name) if replay else solve(r, v, cap, parent, delay)
    kw = dict(cap=cap, rate=speed, trim=trim, power_limit=limit)
    s, runs, hold = fly(r, q, u, steps=1400, **kw)
    if v in ("aligned", "full", "blind", "timed") and max(s["angle_l_deg"], s["angle_r_deg"]) > 0.0001:
        raise AssertionError(f"Unmatched nozzle angles in {name}")
    if trim and s["arm_m"] > 1.0e-4:
        raise AssertionError("Unbalanced force line")
    valid = trim and (s["first_hit_deg"] is None or s["first_hit_deg"] > 5.0)
    fuel = time = delta = None
    if valid:
        # Re-simulate at the same delta-v instead of comparing unlike impulses.
        burn = TARGET_DV * s["burn_s"] / s["along_m_s"]
        match, _, _ = fly(r, q, u, steps=1000, T=burn, **kw)
        if abs(match["along_m_s"] - TARGET_DV) > 1.0e-5:
            raise AssertionError("Velocity matching failed")
        fuel, time = match["propellant_kg"], match["total_s"]
    if name in (
        "full90",
        "high90",
        "limited90",
        "quick90",
        "free30",
        "aligned30",
        "free50",
        "aligned50",
    ):
        check, *_ = fly(r, q, u, steps=2800, **kw)
        delta = abs(check["along_m_s"] - s["along_m_s"])
        if delta > 1e-5:
            raise AssertionError("Time-step dependence")
    stats = dict(
        name=name, valid=valid, **s, time_for_5_s=time, kg_for_5_m_s=fuel, dv_convergence_m_s=delta
    )
    write_json(
        OUT / (name + ".json"),
        dict(
            stats=stats,
            pose_rad=q.tolist(),
            levels=u.tolist(),
            upper_N=BUDGET.tolist(),
            body_axis=r.axis.tolist(),
            root_vector_m=r.offset.tolist(),
            max_other_vectors_m=r.radius,
            power_limit_W=limit,
        ),
    )
    if name in VISIBLE:
        record_runs(name, runs, hold, trim)
    print(name, valid, round(s["prep_s"], 4), round(s["along_m_s"], 4), s["first_hit_deg"], flush=True)
    return stats


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=12)
    p.add_argument("--replay", action="store_true", help="Keep archived configurations")
    p.add_argument("--only", nargs="+", choices=SPECS.keys())
    args = p.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    for a in (30, 50, 90):
        (OUT / f"plantar_{a}.xml").write_text(xml(pitch=a))
    # One deliberately infeasible deployment. Keep its geometric diagnosis
    # outside the accepted flight table and never invoke a burn from this pose.
    r = Rig(90)
    q = r.parallel(HOME)
    poses = np.tile(r.m.qpos0, (1001, 1))
    poses[:, 7:] = np.linspace(HOME, q, 1001)
    gap, (i, j, k) = clearance(r.m, poses, 1, witness=True)
    write_json(
        OUT / "rejected.json",
        dict(
            arm_only_90=False,
            pose_rad=q.tolist(),
            min_gap_m=gap,
            shell_1=r.m.geom(j).name,
            shell_2=r.m.geom(k).name,
            fraction=i / 1000,
        ),
    )
    todo = set(args.only or SPECS)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        while todo:
            now = [k for k in SPECS if k in todo and SPECS[k][3] not in todo]
            if not now:
                raise ValueError("Cyclic dependencies")
            list(pool.map(evaluate, [(name, args.replay) for name in now]))
            todo -= set(now)
    if all((OUT / (k + ".json")).is_file() for k in SPECS):
        rows = [json.loads((OUT / (k + ".json")).read_text())["stats"] for k in SPECS]
        save_csv(OUT / "summary.csv", rows)


if __name__ == "__main__":
    main()
