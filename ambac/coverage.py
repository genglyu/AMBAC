"""Out-of-sample SO(3) evaluation. Failure rows are kept and fail this command."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from .experiment import RESULTS, save_csv
from .guidance import correct, proposal, weights
from .mission import Mission, Options, Weights
from .spatial import Connection, quaternion, rotation

SEED = 27417


def cases(random_count=96):
    rng = np.random.default_rng(SEED)
    unit = Rot.identity()
    examples = [
        (0, 0, 0),
        (0.0001, -0.0002, 0.0004),
        (15, 0, 0),
        (-60, 0, 0),
        (0, 15, 0),
        (0, 0, -15),
        (0, 90, 0),
        (0, -90, 0),
        (53, 90, 42),
        (127, -90, -75),
        (180, 0, 0),
        (0, 180, 0),
        (0, 0, 180),
        (179.999, -0.01, 0.01),
        (23, -8, 6),
        (17, -21, 33),
    ]
    for a in examples:
        yield "edge", unit, Rot.from_euler("ZYX", a, degrees=True)
    for i in range(16):
        start = Rot.random(rng=rng)
        axis = rng.normal(size=3)
        r = Rot.from_rotvec(axis / np.linalg.norm(axis) * (i + 1) * 1.8, degrees=True)
        yield "small", start, start * r
    for _ in range(random_count):
        # Draw independent orientations, not three uniformly sampled angles.
        start, goal = Rot.random(2, rng=rng)
        yield "haar", start, goal


def _flight(job):
    index, group, start, goal, mode, steps, *settings = job
    fields = {
        f"{tag}_{axis}": value
        for tag, q in (("start", start), ("goal", goal))
        for axis, value in zip("wxyz", q, strict=True)
    }
    options = settings[0] if settings else Options(Weights(), mode)
    task = Mission(rotation(goal), rotation(start), options)
    result = dict(case=index, set=group, mode=mode, **fields)
    try:
        s = task.run(steps=steps).stats
        keep = (
            "cycles",
            "duration_s",
            "propellant_kg",
            "positive_work_J",
            "loss",
            "target_angle_deg",
            "attitude_error_deg",
            "final_omega_deg_s",
            "final_joint_rate_deg_s",
            "joint_closure_deg",
            "hold_error_deg",
            "hold_omega_deg_s",
            "hold_joint_drift_deg",
            "min_clearance_m",
            "simultaneous_xyz_fraction",
            "peak_torque_Nm",
            "peak_rate_deg_s",
            "peak_jet_N",
            "max_com_drift_m",
            "H_error_Nms",
            "momentum_rel",
            "energy_rel",
            "linear_impulse_rel",
        )
        result.update({k: s[k] for k in keep})
        result.update(valid=True, reason="", discarded_candidates=len(task.rejections))
    except Exception as exc:
        result.update(
            valid=False, reason=f"{type(exc).__name__} {exc}", discarded_candidates=len(task.rejections)
        )
    return result


def local_rank(conn):
    """Perturb a reciprocal path. Three independent directions generate a
    neighborhood of the identity if the differential has full rank.
    """
    k = np.deg2rad([[40, 30, 85] * 2 + [30, 30, 95] * 2] * 2 + [[0] * 12])
    data = []
    for steps, eps in [(80, 1.0e-3), (160, 1.0e-4), (320, 1.0e-5), (640, 1.0e-6)]:
        matrix = np.zeros((3, 12))
        for axis in range(12):
            d = np.zeros_like(k)
            d[0, axis] = eps
            d[1, axis] = -eps
            matrix[:, axis] = (
                conn.geometric(k + d, steps).as_rotvec() - conn.geometric(k - d, steps).as_rotvec()
            ) / (2 * eps)
        data.append(
            dict(
                steps=steps,
                epsilon_rad=eps,
                matrix=matrix.tolist(),
                singular_values=np.linalg.svd(matrix, compute_uv=False).tolist(),
                reference_error_deg=float(np.rad2deg(conn.geometric(k, steps).magnitude())),
            )
        )
    return dict(keys_deg=np.rad2deg(k).tolist(), trials=data)


def calibration(conn, count=200):
    rng = np.random.default_rng(SEED + 1)
    rows = []
    for i in range(count):
        d = rng.normal(size=3)
        goal_deg = d / np.linalg.norm(d) * weights()["scale"] * rng.uniform(0.15, 1.0)
        target = Rot.from_rotvec(goal_deg, degrees=True)
        init = proposal(goal_deg)
        refined = correct(conn, init, target)

        def error(k, target=target):
            return np.rad2deg((target.inv() * conn.geometric(k, 800)).magnitude())

        rows.append(
            dict(
                case=i,
                x_deg=goal_deg[0],
                y_deg=goal_deg[1],
                z_deg=goal_deg[2],
                raw_deg=error(init),
                corrected_deg=error(refined),
            )
        )
    return rows


def evaluate(out=RESULTS / "spatial", jobs=8, steps=1600, random_count=96):
    out = Path(out)
    out.mkdir(exist_ok=True, parents=True)
    tasks = [
        (i, group, quaternion(start), quaternion(goal), mode, steps)
        for i, (group, start, goal) in enumerate(cases(random_count))
        for mode in ("ambac", "hybrid")
    ]
    rows = []
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        for row in pool.map(_flight, tasks):
            rows.append(row)
            if not row["valid"]:
                print(row, flush=True)
            if len(rows) % 16 == 0:
                print(f"Completed {len(rows)}/{len(tasks)} flights", flush=True)
    keys = list(dict.fromkeys(k for row in rows for k in row))
    save_csv(out / "coverage.csv", [{k: row.get(k, "") for k in keys} for row in rows])
    cn = Connection()
    (out / "rank.json").write_text(json.dumps(local_rank(cn), indent=2) + "\n")
    samples = calibration(cn)
    save_csv(out / "calibration.csv", samples)
    valid = [r for r in rows if r["valid"]]
    for mode in ("ambac", "hybrid"):
        items = [r for r in valid if r["mode"] == mode]
        if items:
            print(mode, len(items), "max hold error", max(r["hold_error_deg"] for r in items))
    if len(valid) != len(tasks):
        raise AssertionError(f"{len(tasks) - len(valid)} rejected flights")
    print("All acceptance checks passed", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--jobs", type=int, default=8)
    p.add_argument("--steps", type=int, default=1600)
    p.add_argument("--random-count", type=int, default=96)
    p.add_argument("--out", type=Path, default=RESULTS / "spatial")
    evaluate(**vars(p.parse_args()))
