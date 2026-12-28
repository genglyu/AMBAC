"""Large-angle translation plus AMBAC, with independently chosen inertial endpoints."""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.spatial.transform import Rotation

from .experiment import save_csv
from .omni import move
from .omni_audit import record, summary
from .origin_study import write_json
from .spatial import quaternion, rotation
from .verniers import OUT, unit

POSES = ("home", "rapid", "standby", "mixed")
SEED = 654710


def commands(seed=SEED):
    """Include singular cases explicitly. Use quaternions throughout."""
    rng = np.random.default_rng(seed)
    for pose in POSES:
        for axis in np.eye(3):
            goal = Rotation.from_rotvec(np.pi * axis)
            yield "principal", pose, quaternion(Rotation.identity()), quaternion(goal), (0, -0.2, 0)
    for key, count in (("oblique_half", 16), ("small", 16), ("uniform", 96)):
        for j in range(count):
            start = Rotation.random(random_state=rng)
            if key == "uniform":
                goal = Rotation.random(random_state=rng)
            else:
                a = np.pi if key == "oblique_half" else np.deg2rad(rng.uniform(0.2, 5.0))
                goal = start * Rotation.from_rotvec(unit(rng.normal(size=3)) * a)
            offset = unit(rng.normal(size=3)) * rng.uniform(0.05, 0.50)
            yield key, POSES[j % len(POSES)], quaternion(start), quaternion(goal), offset


def check(job):
    key, pose, start, goal, delta = job
    identity = dict(category=key, stance=pose)
    for name, values in (("start_", start), ("goal_", goal), ("d", delta)):
        identity.update(
            zip([name + x for x in ("wxyz" if len(values) == 4 else "xyz")], values, strict=True)
        )
    try:
        f = move(pose, vector=delta, start=rotation(start), goal=rotation(goal), warm=True)
        s = f.stats
        cycles = [x for x in f.stages if x["phase"] == "turn"]
        assert len(cycles) == s["cycles"]
        assert all(u["fuel_kg"] == 0 and u["max_force_N"] == 0 for u in cycles)
        closure = max(u["closure_deg"] for u in cycles)
        angle = max(u["cycle_error_deg"] for u in cycles)
        v = np.array([x["end_velocity"] for x in f.stages if x["phase"] in ("push", "turn")])
        dv = np.max(np.linalg.norm(v - v[:1], axis=1))
        if dv > 1.0e-6:
            raise AssertionError("Velocity changed during AMBAC")
        return dict(
            **identity,
            **record(s),
            cycles=len(cycles),
            rotation_deg=s["rotation_deg"],
            closure_deg=closure,
            leg_angle_deg=angle,
            drift_velocity_m_s=dv,
            error="",
        )
    except (AssertionError, ValueError, ArithmeticError) as exc:
        print("Rejected", identity, str(exc), flush=True)
        return dict(
            **identity,
            **record({"arrived": False}),
            cycles=None,
            rotation_deg=None,
            closure_deg=None,
            leg_angle_deg=None,
            drift_velocity_m_s=None,
            error=str(exc) or type(exc).__name__,
        )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8)
    args = p.parse_args()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        data = list(pool.map(check, commands()))
    save_csv(OUT / "rotations.csv", data)
    passed = [r for r in data if r["arrived"]]
    result = dict(
        seed=SEED,
        count=len(data),
        arrived=len(passed),
        categories=Counter(r["category"] for r in passed),
        cycles=Counter(r["cycles"] for r in passed),
    )
    if passed:
        result["maximum"] = summary(passed)["maximum"]
        for k in ("closure_deg", "leg_angle_deg", "drift_velocity_m_s"):
            result["maximum"][k] = max(r[k] for r in passed)
    print(result)
    write_json(OUT / "rotations.json", result)


if __name__ == "__main__":
    main()
