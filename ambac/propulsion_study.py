"""Compare vectoring while accelerating, and one-way pure-couple turns."""

from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .couple import folded, maneuver
from .experiment import save_csv
from .origin import READY, SITES
from .origin_controls import DEST, MIXED
from .origin_study import write_json
from .propulsion import BUDGET, DURATION, THROTTLE, Setting, Trim, launch, plumes
from .spatial_export import orientation

OUT = DEST / "propulsion"
BENDS = (3, 7, 11, 15)
KNEES = (11, 15)
HIPS = (3, 7, 8, 11, 12, 15)
CALVES = (2, 3)
TRIALS = {
    "main": ((), ()),
    "all": ((), ()),
    "base": ((), ()),
    "g": ((), CALVES),
    "knee": (KNEES, ()),
    "kneeg": (KNEES, CALVES),
    "bend": (BENDS, ()),
    "bendg": (BENDS, CALVES),
    "hip": (HIPS, CALVES),
    "swivel": (HIPS, (0, 1, 2, 3)),
}
FOLDS = {"narrow": (46.0, 6.0, -18.0, 61.0), "wide": (49.5, 47.0, 63.0, 53.4)}


def save(name, runs):
    data = {}
    start = 0.0
    for i, r in enumerate(runs):
        ix = np.unique(np.rint(np.linspace(0, len(r.data["t"]) - 1, 321)).astype(int))
        for k in (
            "t",
            "qpos",
            "qvel",
            "com",
            "com_vel",
            "H",
            "jet_position",
            "jet_force",
            "tau",
            "integral",
            "angles_deg",
            "throttle",
        ):
            if k in r.data:
                data[f"{i}_{k}"] = r.data[k][ix] + (start if k == "t" else 0)
        start += r.data["t"][-1]
    np.savez_compressed(OUT / (name + ".npz"), **data)


def translation(name):
    tr = Trim()
    idx, gimbal = TRIALS[name]
    balanced = name not in ("main", "all")
    cap = THROTTLE if balanced else 1e6
    if not balanced:
        z = Setting(READY, np.array([1.0, 1.0, float(name == "all"), float(name == "all")]), np.zeros(4))
    else:
        z = tr.optimize(idx, gimbal) if idx or gimbal else tr.base
    s, r = launch(tr, z, balanced=balanced, cap=cap)
    save(name, r)
    match = None
    if balanced:
        reference = np.linalg.norm(tr.fields(tr.base)[0]) * DURATION / tr.m.body_mass.sum()
        dt = DURATION * reference / s["delta_v_m_s"]
        match, _ = launch(tr, z, duration=dt)
        if abs(match["delta_v_m_s"] - reference) > 1e-5:
            raise AssertionError("Unequal delivered speed change")
    plume = plumes(tr, z.pose, z.angles, z.levels > 1.0e-8)
    row = dict(
        name=name,
        balanced=balanced,
        **s,
        match_duration_s=match["duration_s"] if match else None,
        match_fuel_kg=match["propellant_kg"] if match else None,
        **plume,
    )
    write_json(
        OUT / (name + ".json"),
        dict(
            stats=row,
            same_delta_v=match,
            heading=tr.heading.tolist(),
            pose_deg=np.rad2deg(z.pose).tolist(),
            sites=SITES,
            limit_N=BUDGET.tolist(),
            throttles=z.levels.tolist(),
            angles_deg=np.rad2deg(z.angles).tolist(),
        ),
    )
    return row


def turn(name):
    tr = Trim()
    pose = folded(FOLDS[name])
    s, r = maneuver(tr, pose, orientation(MIXED), n=2000, smoothing=0.4)
    plume = plumes(tr, pose, np.deg2rad(r[1].data["angles_deg"][1:-1]))
    row = dict(name=name, **s, **plume)
    save(name, r)
    write_json(
        OUT / (name + ".json"),
        dict(stats=row, sites=SITES, pose_deg=np.rad2deg(pose).tolist(), limit_N=BUDGET.tolist()),
    )
    return row


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=12) as pool:
        turns = list(pool.map(turn, FOLDS))
        rows = list(pool.map(translation, TRIALS))
    save_csv(OUT / "trim.csv", rows)
    save_csv(OUT / "turn.csv", turns)
    for r in rows + turns:
        print(
            r["name"],
            round(r["duration_s"], 4),
            round(r["propellant_kg"], 4),
            r["first_hit_deg"],
            r["nozzle"],
            r["shell"],
        )


if __name__ == "__main__":
    main()
