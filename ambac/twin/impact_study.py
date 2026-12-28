"""Mid-manoeuvre event jumps followed by measured-state recovery."""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .build import write
from .condition import assemble
from .controller import record_state
from .design import FOLDER as PROFILES
from .design_data import ORDER
from .feedback_flight import rollout
from .impact import event
from .mobility import table
from .recovery import OUT

FOLDER = OUT / "events"
CASES = [(k, mode) for k in ORDER for mode in ("locked", "lost", "hit", "both")] + [
    (k, "leg") for k in ("rx78", "zaku")
]


def source(key):
    c = assemble(key)
    path = PROFILES / "attitude" / "records" / f"{key}_slew_combined_open.npz"
    with np.load(path) as z:
        # A recorded tick close to 45% of the powered part of the stroke.
        i = int(np.argmin(abs(z["t"] - 0.45 * (z["t"][-1] - 2.0))))
        return float(z["t"][i]), record_state(c, z, i)


def make(key, mode, *, snapshot=None):
    t, state = source(key) if snapshot is None else snapshot
    limb = "left_pod" if key.split("_")[0] == "oggo" else "left_arm"
    hit = dict(
        linear_Ns=(assemble(key).plant.gross * np.array([0.8, -1.0, 0.6])).tolist(),
        point_local_m=[0.4, -0.9, 0.5],
    )
    change = {
        "locked": dict(locked=[limb]),
        "lost": dict(missing=[limb]),
        "leg": dict(missing=["left_leg"]),
        "hit": dict(impulse=hit),
        "both": dict(missing=[limb], impulse=hit),
    }[mode]
    return t, event(state, change)


def evaluate(args, *, root=FOLDER, snapshot=None, supply="rcs"):
    key, mode = args
    tag = key + "_" + mode
    dest = root / tag
    dest.mkdir(parents=True, exist_ok=True)
    t, transition = make(key, mode, snapshot=snapshot)
    write(dest / "event.json", transition)
    write(dest / "initial.json", transition["starting_state"])
    write(dest / "change.json", transition["event"])
    job = dict(state=transition["state"], options=dict(self_contact="allow", emergency=True))
    if supply != "rcs":
        job["options"]["supply"] = supply
    write(dest / "input.json", job)
    row = dict(
        id=tag,
        key=key,
        mode=mode,
        time_in_stroke_s=t,
        detached_kg=transition["detached_kg"],
        post_mass_kg=transition["after_kg"],
        initial_speed_m_s=float(np.linalg.norm(transition["state"]["velocity_m_s"])),
        initial_spin_deg_s=float(np.linalg.norm(transition["state"]["omega_body_deg_s"])),
        initial_H_Nms=float(np.linalg.norm(transition["after_H_about_own_com_Nms"])),
        latch_loss_kJ=transition["latch_loss_J"] / 1000,
        incident_P_error_Ns=transition["P_error_Ns"],
        incident_H_error_Nms=transition["H_error_Nms"],
        incident_energy_error_J=transition["energy_error_J"],
        initial_overspeed=transition["out_of_range_rates"],
    )
    try:
        a = rollout(job)
        a.save(dest)
        r = a.report
        c = r["contact"]
        row.update(
            {
                k: r[k]
                for k in (
                    "cutoff_s",
                    "fuel_kg",
                    "work_kJ",
                    "peak_offset_m",
                    "target_error_deg",
                    "speed_frac",
                    "torque_frac",
                    "overspeed_until_s",
                    "min_margin",
                    "P_error_Ns",
                    "H_error_Nms",
                    "energy_error_J",
                )
            }
        )
        row.update(
            normal_Ns=c["normal_Ns"],
            max_depth_m=c["max_depth_m"],
            limit_depth_deg=max(c["limit_depth_deg"], default=0.0),
            contact_work_J=c["work_J"],
            rated_speed_exceeded=r["rated_speed_exceeded"],
        )
        b = rollout(job, resolution=2, cut_at=r["cutoff_s"])
        f = b.report
        write(dest / "refined.json", f)
        row.update(
            half_fuel_kg=f["fuel_kg"],
            half_work_kJ=f["work_kJ"],
            half_error_deg=f["target_error_deg"],
            half_H_error_Nms=f["H_error_Nms"],
            half_P_error_Ns=f["P_error_Ns"],
            half_contact_Ns=f["contact"]["normal_Ns"],
            half_speed_frac=f["speed_frac"],
            passed=True,
            reason="",
        )
    except (ArithmeticError, ValueError) as exc:
        row.update(passed=False, reason=str(exc)[:220])
    write(dest / "status.json", row)
    print(tag, row["passed"], row["reason"], flush=True)
    return row


def run(workers=8):
    FOLDER.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(evaluate, CASES))
    write(FOLDER / "summary.json", rows)
    table(FOLDER / "summary.csv", rows, keys=list(dict.fromkeys(k for row in rows for k in row)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=8)
    run(**vars(parser.parse_args()))
