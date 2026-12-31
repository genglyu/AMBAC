"""Reproducible planning requests for measured joints, spin, and drift.

All starts, including motion captured mid-slew, are passed to the public API.
No fitting or random proposal is involved. Output contains the real full-rate
trajectory, exact initial request, surviving XML and reusable end state.
"""

from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .build import write
from .common import D2R
from .condition import AVAILABLE, assemble
from .controller import record_state, solve
from .design import FOLDER as PROFILE_DIR
from .feedback import request_template
from .mobility import table
from .recovery import OUT

FOLDER = OUT / "planner"
REFERENCE = PROFILE_DIR / "attitude" / "records" / "rx78_slew_combined_open.npz"


def examples():
    # Equal measured hull pose, velocity, body rates and joint angles.
    # Only the signed knee rate changes between the three requests.
    for velocity, label in [(-20, "minus"), (0, "still"), (20, "plus")]:
        yield (
            "knee_" + label,
            dict(
                state=dict(vehicle="rx78", joints=dict(knee_l=dict(angle_deg=42, rate_deg_s=velocity))),
                options=dict(search="fast"),
            ),
        )
    # Deliberately nonzero body rate with zero total angular momentum.
    c = assemble("rx78", joints=dict(knee_l=dict(angle_deg=42, rate_deg_s=20)))
    omega = np.asarray(c.info(c.vehicle(), c.q)["rate_map"]) @ c.dq
    yield (
        "knee_balanced",
        dict(
            state=dict(**c.snapshot(c.q, c.dq), omega_body_deg_s=(omega / D2R).tolist()),
            goal=dict(relative_rotvec_deg=[1.0, -1.0, 0.6]),
            options=dict(mode="ambac", bounds=dict(fuel_kg=0)),
        ),
    )
    # Measured states from a real free-flight record, not poses interpolated
    # in joint space. Each sample starts an independent replan.
    c = assemble("rx78")
    with np.load(REFERENCE) as z:
        for tick in (3, 8, 12, 14, 18, 21):
            state = record_state(c, z, tick)
            yield (
                f"mid_{round(1000 * z['t'][tick]):04d}",
                dict(
                    state=state,
                    goal=dict(relative_rotvec_deg=[0.75, 0.5, -1]),
                    options=dict(mode="ambac", bounds=dict(fuel_kg=0)),
                ),
            )
    yield (
        "zaku_damaged",
        dict(
            state=dict(
                vehicle="zaku",
                limbs={"left_arm": "missing"},
                joints=dict(
                    knee_l=dict(angle_deg=42, rate_deg_s=-8, effort_scale=0.65),
                    elbow_r=dict(angle_deg=45, state="locked"),
                ),
                ports={"rcs_cap_r": 0.6},
                attitude_zyx_deg=[20, -15, 10],
                omega_body_deg_s=[6, -8, 10],
                velocity_m_s=[2, -2, 1],
            ),
            goal=dict(attitude_wxyz=[1, 0, 0, 0], velocity_m_s=[0, 0, 0]),
            options=dict(
                strategy="compare",
                weights=dict(fuel=2, work=0.25, time=1, travel=0.25),
                bounds=dict(min_margin=0.08),
                gains=[0.15, 0.5, 0.8],
            ),
        ),
    )
    yield (
        "ball_rigid",
        dict(
            state=dict(vehicle="ball", limbs=dict(left_arm="locked", right_arm="locked")),
            goal=dict(relative_rotvec_deg=[30, -30, 30]),
            options=dict(search="fast"),
        ),
    )
    yield (
        "zeong_loop",
        dict(
            state=dict(vehicle="zeong"),
            goal=dict(relative_rotvec_deg=[0.3, -0.8, 0.2]),
            options=dict(mode="ambac"),
        ),
    )
    yield (
        "oggo_drum",
        dict(
            state=dict(
                vehicle="oggo",
                joints=dict(
                    elbow_r=dict(rate_deg_s=5), drum_pitch_r=dict(angle_deg=-10, state="locked")
                ),
            ),
            goal=dict(relative_rotvec_deg=[0, 0, 6]),
            options=dict(search="fast"),
        ),
    )
    yield (
        "rx78_cruise",
        dict(
            state=dict(
                vehicle="rx78",
                attitude_zyx_deg=[135, -75, 17],
                com_m=[15, -8, 7],
                velocity_m_s=[2, -3, 1.5],
                joints=dict(elbow_r=dict(state="locked", angle_deg=75), knee_l=dict(angle_deg=50)),
            ),
            goal=dict(relative_rotvec_deg=[2, -2, 2], velocity_m_s=[2, -3, 1.5]),
            options=dict(mode="ambac"),
        ),
    )


def plan(item):
    name, job = item
    sol = solve(job)
    dest = FOLDER / name
    sol.save(dest)
    r = sol.report
    m = r["chosen"]
    write(dest / "input.json", job)
    row = dict(
        case=name,
        key=r["state"]["vehicle"],
        method=m["name"],
        H0_Nms=r["initial_momentum"]["total_norm_Nms"],
        body_rate_deg_s=float(np.linalg.norm(r["initial_momentum"]["omega_body_deg_s"])),
        braked_rate_deg_s=float(np.linalg.norm(r["captured_momentum"]["omega_body_deg_s"])),
        capture_s=m["capture_s"],
        time_s=m["time_s"],
        fuel_kg=m["fuel_kg"],
        work_kJ=m["work_kJ"],
        margin=m["min_margin"],
        error_deg=m["target_error_deg"],
        half_error_deg=r["refined"]["target_error_deg"],
        peak_torque=m["peak_torque"],
        max_H_error_Nms=m["max_H_error_Nms"],
        max_P_error_Ns=m["max_P_error_Ns"],
        verified_trials=sum(t["passed"] for t in r["trials"]),
        candidates=len(r["trials"]),
        plan_ms=r["plan_ms"],
        wall_ms=r["wall_ms"],
    )
    print(name, m["name"], round(m["time_s"], 3), round(m["fuel_kg"], 4), flush=True)
    return row


def run():
    FOLDER.mkdir(exist_ok=True, parents=True)
    templates = FOLDER / "templates"
    templates.mkdir(exist_ok=True)
    for k in AVAILABLE:
        write(templates / (k + ".json"), request_template(k))
    with ProcessPoolExecutor(6) as pool:
        rows = list(pool.map(plan, list(examples())))
    # Pass a measured terminal snapshot, including moving-frame coordinates,
    # into a new manoeuvre without reinitialising posture or velocity.
    import json

    a = FOLDER / "rx78_cruise"
    name = "rx78_continue"
    state = json.loads((a / "next_state.json").read_text())
    rows.append(
        plan(
            (
                name,
                dict(
                    state=state,
                    goal=dict(velocity_m_s=[2, -3, 1.5], relative_rotvec_deg=[-1, 2, -1]),
                    options=dict(mode="ambac"),
                ),
            )
        )
    )
    with np.load(a / "flight.npz") as first, np.load(FOLDER / name / "flight.npz") as second:
        for k in ("qpos", "qvel", "com", "velocity", "H"):
            if not np.allclose(first[k][-1], second[k][0], atol=1.0e-7, rtol=1.0e-9):
                raise AssertionError("Discontinuous restart: " + k)
    write(FOLDER / "summary.json", rows)
    table(FOLDER / "summary.csv", rows)


if __name__ == "__main__":
    run()
