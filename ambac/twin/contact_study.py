"""Controlled self-impacts on all five vehicles.

Move the chosen joint(s) towards a geometric first-contact angle with nominal
time-to-contact of 20 ms. Test passive and powered branches from the same
pre-impact measurement at two integration resolutions.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .build import write
from .common import D2R
from .condition import assemble
from .contact_coast import compare, release
from .design_data import ORDER
from .feedback_flight import rollout
from .mobility import table
from .recovery import OUT

FOLDER = OUT / "contacts"
PAIRS = [(key, "arm") for key in ORDER] + [(key, "leg") for key in ("rx78", "zaku")]
CASES = [(key, part, speed) for key, part in PAIRS for speed in (12, 28)]


def approach(key, part="arm", speed=12):
    c = assemble(key, physical=True)
    r = c.vehicle()
    family = c.plant.name
    if part == "leg" and family in ("rx78", "zaku"):
        names = ["hip_out_l", "hip_out_r"]
        finish = -5
    elif part != "arm":
        raise ValueError((key, part))
    elif family in ("rx78", "zaku"):
        names, finish = ["shoulder_out_l"], -6
    elif family == "ball":
        names, finish = ["pitch_l"], 60
    elif family == "zeong":
        names, finish = ["spread_l"], 0
    else:
        names, finish = ["drum_pitch_l"], 5
    indices = [list(c.joints).index(n) for n in names]
    q = c.q.copy()
    start = q[indices[0]] / D2R
    sign = np.sign(finish - start)
    if key != family:
        # On a recalibrated plant an old endpoint may no longer touch,
        # or may be on the far side of a narrow collision interval.
        # Walk towards the same signed stop to bracket the first hit.
        stop = r.range[int(sign > 0), indices[0]] / D2R
        for angle in np.linspace(start, stop, int(abs(stop - start) * 4) + 2)[1:]:
            q[indices] = angle * D2R
            r.at(q)
            if r.d.ncon:
                finish = angle
                break
            start = angle
        else:
            raise ValueError(f"No contact along {names} on {key}")
    q[indices] = finish * D2R
    r.at(q)
    if not r.d.ncon:
        raise ValueError("Failed to bracket a contact")
    for _ in range(50):
        angle = 0.5 * (start + finish)
        q[indices] = angle * D2R
        r.at(q)
        if r.d.ncon:
            finish = angle
        else:
            start = angle
    incoming = start - 0.020 * speed * sign
    return dict(
        state=dict(
            vehicle=key,
            joints={n: dict(angle_deg=float(incoming), rate_deg_s=float(sign * speed)) for n in names},
        ),
        options=dict(self_contact="allow", emergency=True),
    )


def one(spec, *, root=FOLDER, supply="rcs"):
    key, part, speed = spec
    name = f"{key}_{part}_{speed}"
    folder = root / name
    folder.mkdir(exist_ok=True, parents=True)
    job = approach(*spec)
    if supply != "rcs":
        job["options"]["supply"] = supply
    write(folder / "input.json", job)
    row = dict(id=name, key=key, part=part, rate_deg_s=speed)
    phase = "coast"
    try:
        free = compare(job)
        free.save(folder / "passive")
        f = free.report
        base = f["contact"]
        if not base["normal_Ns"] > 0:
            raise AssertionError("No physical impact")
        first = base["episodes"][0]
        transfer = f["transfer"]
        # Each arm may contain several colocated shoulder bearings. Count
        # only the parent joint at the root of the entire appendage.
        branch = {"ball": "pitch", "zeong": "pitch", "oggo": "drum_pitch"}.get(
            key.split("_")[0], "shoulder_pitch"
        )
        if part == "leg":
            branch = "hip_pitch"
        links = {item["joint"]: item for item in transfer["links"]}
        if np.linalg.norm(links[branch + "_l"]["extra_parent_Ns"]) < 1e-3:
            raise AssertionError("No load transmitted to the root bearing")
        row.update(
            pair=first["link1"] + "/" + first["link2"],
            first_s=first["start_s"],
            passive_normal_Ns=base["normal_Ns"],
            passive_depth_m=base["max_depth_m"],
            passive_work_J=base["work_J"],
            passive_delta_E_J=f["energy_change_J"],
            passive_hull_effect_deg_s=f["body_spin_effect_deg_s"],
            passive_hinge_effect_deg_s=f["peak_hinge_effect_deg_s"],
            passive_P_error_Ns=f["P_error_Ns"],
            passive_H_error_Nms=f["H_error_Nms"],
            passive_energy_error_J=f["energy_error_J"],
            uninstrumented_error=f["unobserved_replay_error"],
            transmitted_branch=branch,
            extra_parent_left_Ns=links[branch + "_l"]["extra_parent_norm_Ns"],
            extra_parent_right_Ns=links[branch + "_r"]["extra_parent_norm_Ns"],
            max_subtree_P_error_Ns=transfer["max_subtree_P_error_Ns"],
            max_subtree_H_error_Nms=transfer["max_subtree_H_error_Nms"],
            max_direct_error=transfer["max_direct_error"],
        )
        phase = "refined coast"
        fine = release(job, resolution=2).report
        write(folder / "passive" / "refined.json", fine)
        row.update(
            passive_half_normal_Ns=fine["contact"]["normal_Ns"],
            passive_half_depth_m=fine["contact"]["max_depth_m"],
            passive_half_energy_error_J=fine["energy_error_J"],
            passive_half_P_error_Ns=fine["P_error_Ns"],
            passive_half_H_error_Nms=fine["H_error_Nms"],
            half_subtree_P_error_Ns=fine["transfer"]["max_subtree_P_error_Ns"],
            half_subtree_H_error_Nms=fine["transfer"]["max_subtree_H_error_Nms"],
        )
        phase = "recovery"
        run = rollout(job)
        run.save(folder / "recovery")
        r = run.report
        c = r["contact"]
        if not c["normal_Ns"] > 0:
            raise AssertionError("Expected pre-command self-collision")
        row.update(
            normal_Ns=c["normal_Ns"],
            depth_m=c["max_depth_m"],
            contact_work_J=c["work_J"],
            limit_depth_deg=max(c["limit_depth_deg"], default=0.0),
            limit_work_J=c["limit_work_J"],
            limit_impulse_Nms=float(np.linalg.norm(c["limit_impulse_Nms"])),
        )
        for k in (
            "cutoff_s",
            "fuel_kg",
            "work_kJ",
            "min_margin",
            "torque_frac",
            "speed_frac",
            "rated_speed_exceeded",
            "overspeed_until_s",
            "target_error_deg",
            "hold_rate_deg_s",
            "hold_speed_m_s",
            "joint_drift_deg",
            "P_error_Ns",
            "H_error_Nms",
            "energy_error_J",
        ):
            row[k] = r[k]
        phase = "refined recovery"
        b = rollout(job, resolution=2, cut_at=r["cutoff_s"])
        write(folder / "recovery" / "refined.json", b.report)
        h = b.report
        row.update(
            half_normal_Ns=h["contact"]["normal_Ns"],
            half_depth_m=h["contact"]["max_depth_m"],
            half_error_deg=h["target_error_deg"],
            half_fuel_kg=h["fuel_kg"],
            half_work_kJ=h["work_kJ"],
            half_H_error_Nms=h["H_error_Nms"],
            half_P_error_Ns=h["P_error_Ns"],
            half_speed_frac=h["speed_frac"],
            half_energy_error_J=h["energy_error_J"],
            passed=True,
            reason="",
        )
    except (ArithmeticError, ValueError) as e:
        row.update(passed=False, reason=(phase + ": " + str(e))[:220])
    write(folder / "status.json", row)
    print(name, row["passed"], row["reason"], flush=True)
    return row


def run(workers=8):
    FOLDER.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(one, CASES))
    write(FOLDER / "summary.json", rows)
    table(FOLDER / "summary.csv", rows, keys=list(dict.fromkeys(k for row in rows for k in row)))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=8)
    run(**vars(cli.parse_args()))
