"""Shield-bearing RX. Verified front guards and deliberate release maneuvers.

Standalone and mesh-independent. Do not reuse the shield after the split.
"""

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .common import D2R
from .flight import norm
from .guard import (
    ARMS,
    DIRECTORY,
    GUARDS,
    START,
    TARGETS,
    balanced_pose,
    check_path,
    coverage,
    pose,
    projection,
    quality,
    shoulder_trace,
    transition,
)
from .impulse import Throw, keep_comparison
from .payload import Load, load_frames, models, simulate, verification
from .strategy import Loss

# Arm angles before the backswing. Each design starts at rest.
THROWS = {
    "sidestep": ([-28, 36, -4, 80, 84], [0.0, -0.2, 0.0], [0.0, 0.0, 0.0]),
    "retreat": ([-16, 12, 0, 100, 68], [-0.2, 0.0, 0.0], [0.0, 0.0, 30.0]),
    "compound": ([4, 8, 12, 24, -28], [-0.2, -0.05, -0.05], [-4.0, -6.0, 30.0]),
}
TRIALS = (*GUARDS, *THROWS, "unbraked", "boosted")


def measure_front(z, row):
    """The local forward axis and the original line of sight are different."""
    x = z["qpos"]
    i = round(row["cut_s"] / row["step_s"])
    theta = Rotation.from_quat(x[i, 3:7], scalar_first=True)
    along = theta.inv().apply([1.0, 0.0, 0.0])
    box = load_frames({k: z[k][i : i + 1] for k in ["qpos", "shield"]}, Load())["shield"]
    center, A, size = box
    fixed = coverage(center[0], A[0], size, along)
    q = x[i, 7:]
    expected = projection(q)
    directions = (0.0, -15.0, 15.0, -30.0, 30.0, -45.0, 45.0)
    scans = []
    for az in directions:
        for el in [0.0, -15.0, 15.0]:
            result = projection(q, az, el)
            scans.append(
                dict(
                    az_deg=az,
                    el_deg=el,
                    total_pct=result["total_pct"],
                    **{k + "_pct": a["percent"] for k, a in result.items() if k in TARGETS},
                )
            )
    return dict(inertial=fixed, frontal=expected, directions=scans)


def controller(plants, name, factor=1.0, spec=None):
    rig = plants[0]
    if name in GUARDS:
        target = balanced_pose(rig, name)
        return transition(target, 2.0), dict(q_end_deg=(target / D2R).tolist())
    design = "sidestep" if name == "boosted" else "retreat" if name == "unbraked" else name
    arm, d, w = THROWS[design] if spec is None else spec
    q = pose(arm)
    if name == "boosted":
        factor = 2.0
    if factor != 1.0 and np.any(w):
        raise ValueError("Only straight free ejections admit pure clock scaling")
    velocity = np.asarray(d) * factor
    turn = bool(np.any(w))
    planner = Throw(plants, q, 1.6 / factor, 1.6 if turn else 0.0, 2.0 if turn else 0.0, 0.045)
    rates, H = planner.plan(velocity, w)
    brake = planner.brake if name != "unbraked" else 0.0
    wait = planner.wait if name != "unbraked" else planner.wait + planner.brake
    meta = dict(
        target_velocity_m_s=velocity.tolist(),
        target_rotvec_deg=w if name != "unbraked" else None,
        requested_spin_Nms=(1000.0 * H).tolist(),
        factor=factor,
        energy_release_kJ=float(0.0005 * rates @ planner.E @ rates),
    )
    return dict(mode="aimed", q=q, rates=rates, duration=planner.sweep, wait=wait, brake=brake), meta


def assess(z, row, load=None):
    if load is None:
        load = Load()
    verification(z, row, load)
    k = round(row["cut_s"] / row["step_s"])
    rotation = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
    row.update(
        action_s=row["cut_s"] - row["start_s"],
        peak_rotation_deg=float(rotation.magnitude().max() / D2R),
        turn_vector_deg=(rotation[k].as_rotvec() / D2R).tolist(),
        shoulder=shoulder_trace(z, row, load),
        q_end_deg=(z["qpos"][k, 7:] / D2R).tolist(),
    )
    if row["release_s"] is None:
        row.update(measure_front(z, row))
        return row
    vel = np.array(row["target_velocity_m_s"])
    v = (z["retained_com"][-1] - z["retained_com"][k]) / (z["t"][-1] - z["t"][k])
    actual = z["retained_com"][k] - z["retained_com"][0]
    desired = vel * (row["cut_s"] - row["mid_s"])
    j = round(row["mid_s"] / row["step_s"])
    e = norm(z["spin"][j] - row["requested_spin_Nms"])
    row.update(
        retained_velocity_m_s=v.tolist(),
        velocity_error_m_s=float(norm(v - vel)),
        displacement_m=actual.tolist(),
        displacement_error_m=float(norm(actual - desired)),
        spin_error_Nms=float(e),
        joint_rate_design_peak_deg_s=float(abs(z["qvel"][:, 6:]).max() / D2R),
        peak_Nm=float(abs(z["tau"]).max()),
    )
    if row["target_rotvec_deg"] is not None:
        target = Rotation.from_rotvec(np.array(row["target_rotvec_deg"]) * D2R)
        row["turn_error_deg"] = float((target.inv() * rotation[k:]).magnitude().max() / D2R)
        row["passed"] = bool(row["passed"] and row["stable"] and row["turn_error_deg"] < 0.005)
    row["passed"] = bool(
        row["passed"]
        and row["velocity_error_m_s"] < 1.0e-5
        and row["displacement_error_m"] < 0.0001
        and e < 0.2
    )
    return row


def run(name, plants, dt=0.002, factor=1.0, spec=None):
    args, targets = controller(plants, name, factor, spec)
    z, row = simulate(plants, dt=dt, **args)
    row.update(targets, name=name)
    assess(z, row)
    return z, row


def study_one(job):
    name, step, output = job
    dt = step / 2 if name == "boosted" else step
    with TemporaryDirectory() as tmp:
        rating = 2.0 if name == "boosted" else 1.0
        plants = models(output=tmp, roll=True, rating=rating)
        z, row = run(name, plants, dt)
        if name in GUARDS:
            q = np.asarray(row["q_end_deg"]) * D2R
            row["translation"] = quality(plants[0], q)
            check = check_path(q, n=1001, main=True)
            if not check["passed"]:
                raise ValueError(check)
            row["pack_clearance"] = check
        elif name in THROWS:
            _, velocity, turn = THROWS[name]
            ref, comparison = keep_comparison(
                plants, z["qpos"][0, 7:], velocity, turn, row["action_s"], resolution=round(0.01 / dt)
            )
            row["control"] = comparison
            row["saved_kg"] = comparison["fuel_kg"] - row["fuel_kg"]
            row["saved_pct"] = 100.0 * row["saved_kg"] / comparison["fuel_kg"]
            row["loss"] = Loss().total(row["action_s"], row["fuel_kg"], row["work_kJ"])
            row["control_loss"] = Loss().total(
                row["action_s"], comparison["fuel_kg"], comparison["work_kJ"]
            )
            row["break_even_work_weight"] = (
                0.4 * row["saved_kg"] * 0.3 / (row["work_kJ"] - comparison["work_kJ"])
            )
            if step == 0.002:
                np.savez_compressed(
                    output / (name + "_control.npz"),
                    **{
                        k: ref[k]
                        for k in (
                            "t",
                            "qpos",
                            "qvel",
                            "u",
                            "integrals",
                            "retained_velocity",
                            "retained_displacement",
                            "tau",
                            "force",
                            "H",
                        )
                    },
                )
            row["passed"] = bool(row["passed"] and comparison["passed"])
        if step == 0.002 and row["passed"]:
            np.savez_compressed(output / (name + ".npz"), **z)
    print(
        name,
        dt,
        row["passed"],
        "work",
        round(row["work_kJ"], 3),
        "kg",
        round(row["fuel_kg"], 4),
        "turn",
        np.round(row["turn_vector_deg"], 4),
        "balance",
        round(row["balance_J"], 6),
        flush=True,
    )
    return row


def similarity(factor):
    with TemporaryDirectory() as tmp:
        plants = models(output=tmp, roll=True, rating=max(1.0, factor))
        _, a = run("sidestep", plants, 0.001 if factor > 1 else 0.002, factor)
    if not a["passed"]:
        raise ArithmeticError(a)
    return dict(
        factor=factor,
        rate_rating=max(1.0, factor),
        torque_rating=max(1.0, factor) ** 2,
        **{
            k: a[k]
            for k in (
                "action_s",
                "shield_speed_m_s",
                "retained_speed_m_s",
                "peak_Nm",
                "peak_power_kW",
                "work_kJ",
                "joint_rate_design_peak_deg_s",
                "free_drift_deg",
                "peak_joint_rate_ratio",
                "peak_torque_ratio",
                "passed",
            )
        },
    )


def suite(output=DIRECTORY, workers=8):
    output = Path(output)
    output.mkdir(exist_ok=True, parents=True)
    plants = models(output=output, roll=True)
    models(output=output / "boosted", roll=True, rating=2.0)
    base = quality(plants[0], START)
    with ProcessPoolExecutor(workers) as pool:
        data = list(pool.map(study_one, [(k, dt, output) for dt in (0.002, 0.001) for k in TRIALS]))
        sensitivity = list(pool.map(similarity, (0.25, 0.5, 0.8, 1.0, 1.25, 1.6, 2.0)))
    cases, fine = [{a["name"]: a for a in group} for group in (data[: len(TRIALS)], data[len(TRIALS) :])]
    args, _ = controller(plants, "unbraked")
    args["wait"] = 0.0
    z, loose = simulate(plants, dt=0.002, **args)
    verification(z, loose, Load())
    failed = loose["checks"]["body"]
    reject = dict(
        reason="all servos off immediately after follow-through",
        contacts=failed,
        first_contact_s=0.002 * min(failed.values()) if failed else None,
    )
    locked = {}
    for k, angles in ARMS.items():
        q = pose(angles)
        q[4] = 0.0
        locked[k] = dict(no_roll=projection(q), check=check_path(q, n=501))
    info = dict(
        cases=cases,
        half_step=fine,
        negative_control=reject,
        scaling=sensitivity,
        baseline=base,
        targets=TARGETS,
        no_roll=locked,
        rating_note="boosted doubles joint speed and quadruples motor torque limits",
    )
    write(output / "summary.json", info)
    keys = [
        "name",
        "step_s",
        "action_s",
        "release_s",
        "cut_s",
        "shield_speed_m_s",
        "retained_speed_m_s",
        "net_turn_deg",
        "free_drift_deg",
        "turn_error_deg",
        "peak_rotation_deg",
        "velocity_error_m_s",
        "work_kJ",
        "fuel_kg",
        "saved_kg",
        "saved_pct",
        "peak_power_kW",
        "peak_joint_rate_ratio",
        "peak_torque_ratio",
        "joint_reserve",
        "balance_Ns",
        "balance_Nms",
        "balance_J",
        "stable",
        "passed",
    ]
    with (output / "summary.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(data)
    with (output / "scaling.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(sensitivity[0]))
        w.writeheader()
        w.writerows(sensitivity)
    if not all(s["passed"] for s in data):
        raise ArithmeticError(
            "Shield verification failed " + str([r["name"] for r in data if not r["passed"]])
        )
    if output == DIRECTORY:
        from .mobility import shoulder

        shoulder()
    return info


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--out", type=Path)
    parser.add_argument(
        "--aim", nargs=3, type=float, metavar=("VX", "VY", "VZ"), help="Retained body Δv, m/s"
    )
    parser.add_argument(
        "--angle", nargs=3, type=float, default=[0.0, 0.0, 0.0], help="Desired rotation vector, degrees"
    )
    parser.add_argument("--arm", nargs=5, type=float, default=THROWS["retreat"][0])
    a = parser.parse_args()
    if a.aim:
        folder = a.out or DIRECTORY.parent / "custom"
        plants = models(output=folder, roll=True)
        z, info = run("custom", plants, spec=(a.arm, a.aim, a.angle))
        write(folder / "trial.json", info)
        if not info["passed"]:
            raise SystemExit("Rejected. Inspect trial.json for physical limits and clearance.")
        np.savez_compressed(folder / "trial.npz", **z)
    else:
        suite(a.out or DIRECTORY, a.workers)
