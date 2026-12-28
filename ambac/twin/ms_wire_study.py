"""Paired MSN-02 release, excursion, recoil control, recovery and lock tests."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import lru_cache
from pathlib import Path

import numpy as np

from .build import write
from .condition import assemble
from .feedback_flight import rollout
from .ms_aperture import load_mesh, replay
from .ms_latch import latch
from .ms_reel import Experiment
from .ms_tether import OUT, Coupled, stats
from .ms_wire_checks import check
from .ms_wire_mesh import verify_wire
from .state_study import write_rows

STUDY = {
    "dual": {},
    "left": dict(sides="l"),
    "right": dict(sides="r"),
    "pd": dict(mother="feedback", sides="l"),
    "attitude": dict(mother="attitude", sides="l"),
    "off": dict(mother="off", sides="l"),
    "passive": dict(hand="cold"),
    "parallel": dict(hand="fixed"),
    "diagonal": dict(hand="parked"),
    "unrestricted": dict(hand="steer"),
    "no_reel": dict(reel="free"),
    "constant": dict(reel="constant"),
    "no_guide": dict(collar=False),
    "uncentred": dict(centering=0.0),
    "no_lead": dict(align_s=0.0),
    "wider": dict(offset=1.6),
    "reach": dict(distance=32.0, outward=14.0, inward=16.0),
    "light": dict(pull=2200.0),
    "minimum": dict(pull=1300.0),
    "economy": dict(start_range=10.0, end_range=10.0, pull=1700.0),
    "quick": dict(outward=9.0, inward=10.0, arrival=0.57),
    "rush": dict(outward=8.0, inward=9.0, arrival=0.63),
    "strong": dict(pull=5000.0),
    "damped": dict(stiffness=280000.0, damping=7800.0),
    "soft": dict(stiffness=120000.0, damping=4200.0),
    "limited": dict(gimbal=28.0),
    "moderate": dict(gimbal=25.0, spread=24.0),
    "small": dict(gimbal=20.0, spread=19.0),
    "shallow": dict(gimbal=15.0, spread=14.0),
    "slow": dict(slew=15.0),
    "half_slew": dict(slew=5.0),
    "fixed": dict(drive="fixed"),
    "deploy": dict(drive="deploy"),
    "failed": dict(disabled=("front_l", "aft_2", "rcs_aux_15")),
}
REFINE = {
    "dual",
    "left",
    "right",
    "pd",
    "economy",
    "quick",
    "reach",
    "light",
    "deploy",
    "failed",
    "unrestricted",
    "parallel",
}
CONTINUE = {"dual", "left", "right", "economy", "quick", "reach", "failed"}
# The three outlets in the original failed control have zero nominal
# impulse. Test failures of the highest-use circuits separately.
FAULTS = {
    "chest_left": dict(disabled=("chest_l",)),
    "chest_pair": dict(disabled=("chest_l", "chest_r")),
    "control_aux": dict(disabled=("rcs_aux_10",)),
    "aux_pair": dict(disabled=("rcs_aux_10", "rcs_aux_7")),
    "high_use": dict(disabled=("chest_l", "chest_r", "rcs_aux_10")),
    "asymmetric": dict(sides="l", disabled=("chest_l", "rcs_aux_17")),
}


def timing(sim, report):
    """Summaries of motion and recovery are distinct from mesh certification."""
    control = report["schedule_s"]
    report["near_alignment_s"] = control["end"] - control["align"]
    report["recoil_Ns"] = sim.cfg.kick * len(sim.cfg.sides)
    report["release_J"] = sim.change["separation_work_J"]
    report["positive_drive_J"] = (
        report["release_J"]
        + report["initial_payout_energy_J"]
        + report["reel_input_J"]
        + report["collar_input_J"]
    )
    report["effort"] = {
        "fuel_kg": report["total_fuel_kg"],
        "time_s": report["duration_s"],
        "positive_drive_kJ": report["positive_drive_J"] * 0.001,
    }
    report["route_ok"] = bool(
        sim.reason == "ready" and report["station_ok"] and not report["proxy_hits"]
    )
    report["stable"] = bool(
        report["max_mother_deg"] <= 0.25
        and report["max_displacement_m"] <= 0.05
        and report["final_angle_deg"] <= 0.001
        and report["final_omega_deg_s"] <= 0.001
        and report["final_speed_m_s"] <= 1.0e-5
    )


@lru_cache(maxsize=1)
def skin(archive):
    return load_mesh(archive, "zeong")


def simulate(name, cfg, folder, archive, dt, *, save=True):
    sim = Coupled(cfg, dt)
    z = sim.run()
    r = check(sim, z, stats(sim, z))
    timing(sim, r)
    r["config"] = asdict(cfg)
    r["refined_state"] = dt < 0.01
    if save:
        write(folder / "release.json", sim.change)
        (folder / "flight.xml").write_text(sim.xml + "\n")
        np.savez_compressed(folder / "flight.npz", **z)
        np.savetxt(folder / "tick_ms.csv", sim.tick_ms, header="ms", comments="")
    if archive:
        r["skin"] = verify_wire(skin(archive), cfg, z)
    finalise(r)
    if sim.reason == "ready" and r["route_ok"] and r["brief_pass"] is not False:
        r["lock"], coast = latch(sim, z)
        if save:
            write(folder / "after_unlock.json", r["lock"]["after_unlock"])
            np.savez_compressed(folder / "coast.npz", **coast)
    elif save:
        for generated in ("after_unlock.json", "coast.npz"):
            (folder / generated).unlink(missing_ok=True)
    if (name in CONTINUE or name in FAULTS) and r.get("lock") and r["route_ok"]:
        job = dict(r["lock"]["after_unlock"], goal=dict(relative_rotvec_deg=[2.0, -4.0, 3.0]))
        try:
            f = rollout(job, resolution=1 if save else 2)
            if save:
                f.save(folder / "next")
            r["continuation"] = {
                k: f.report[k]
                for k in ("cutoff_s", "fuel_kg", "target_error_deg", "hold_rate_deg_s", "hold_speed_m_s")
            }
            if archive:
                ids = f.report.get("gimbal", {}).get("ids", [])
                p = assemble(job["state"]["vehicle"]).plant
                r["continuation"]["skin"] = replay(p, skin(archive), f.series, ids)
        except (ValueError, ArithmeticError) as exc:
            r["continuation"] = dict(reason=str(exc))
    return r


def finalise(r):
    if "skin" not in r:
        r["strict_pass"] = r["brief_pass"] = None
        return
    log = r["skin"]
    r["strict_pass"] = bool(r["route_ok"] and r["stable"] and not log["hits"])
    solid = any(k.startswith(("contact/", "cable/", "fairlead/")) for k in log["hits"])
    r["brief_pass"] = bool(r["route_ok"] and r["stable"] and not solid and log["exposure"]["brief_ok"])


def one(args):
    name, params, root, archive, refine = args
    folder = root / name
    folder.mkdir(exist_ok=True, parents=True)
    cfg = Experiment(**params)
    write(folder / "input.json", asdict(cfg))
    r = simulate(name, cfg, folder, archive, 0.01)
    write(folder / "result.json", r)
    if refine:
        half = simulate(name, cfg, folder, archive, 0.005, save=False)
        write(folder / "refined.json", half)
        r["half"] = {
            k: half[k]
            for k in (
                "status",
                "duration_s",
                "peak_energy_error_J",
                "max_mother_deg",
                "total_fuel_kg",
                "max_tension_N",
                "strict_pass",
                "brief_pass",
            )
        }
        if half.get("lock"):
            r["half"].update({k: half["lock"][k] for k in ("post_coast_omega_deg_s", "projection_m")})
        write(folder / "result.json", r)
    else:
        (folder / "refined.json").unlink(missing_ok=True)
    row = summarise(name, r)
    print(
        name,
        row["status"],
        row["strict_pass"],
        row["first_hit_s"],
        round(row["total_fuel_kg"], 3),
        flush=True,
    )
    return row


def summarise(name, r):
    row = dict(
        id=name,
        sides=r["config"]["sides"],
        **{
            k: r[k]
            for k in (
                "status",
                "route_ok",
                "stable",
                "strict_pass",
                "brief_pass",
                "duration_s",
                "max_tension_N",
                "max_reel_W",
                "max_reel_m_s",
                "max_mother_deg",
                "manoeuvre_peak_deg",
                "final_approach_peak_deg",
                "max_displacement_m",
                "final_angle_deg",
                "final_omega_deg_s",
                "mother_fuel_kg",
                "hand_fuel_kg",
                "total_fuel_kg",
                "positive_drive_J",
                "net_reel_J",
                "line_heat_J",
                "peak_P_error_Ns",
                "peak_H_error_Nms",
                "peak_energy_error_J",
                "saturated_ticks",
                "control_ms_p50",
                "control_ms_p95",
            )
        },
    )
    first = r.get("skin", {}).get("first_hit_s")
    lock = r.get("lock", {})
    hands = r["hands"].values()
    row.update(
        first_hit_s=first,
        first_hits=" ".join(
            k for k, v in r.get("skin", {}).get("hits", {}).items() if v["first_s"] == first
        ),
        capture_s=max((h.get("capture_s", 0.0) for h in hands), default=0.0) or None,
        gate_error_mm=max(
            (1000 * h["arrival"]["radial_m"] for h in hands if "arrival" in h), default=None
        ),
        station_error_mm=max(
            (1000 * h["station_error_m"] for h in hands if h["station_error_m"] is not None),
            default=None,
        ),
        min_pin_gap_mm=min(
            (1000 * d for d in r.get("skin", {}).get("min_pin_clearance_m", {}).values()), default=None
        ),
        projection_um=1.0e6 * lock["projection_m"] if lock else None,
        coast_omega_deg_s=lock.get("post_coast_omega_deg_s"),
        coast_speed_m_s=lock.get("post_coast_speed_m_s"),
        next_error_deg=r.get("continuation", {}).get("target_error_deg"),
        next_clear=r.get("continuation", {}).get("skin", {}).get("exposure", {}).get("clear"),
        line_moment_Nm=r["loads"]["peak_combined_line_Nm"],
        brake_fraction=r["loads"]["peak_brake_fraction"],
        hand_fraction=max(h["peak_fraction"] for h in hands),
        hand_peak_deg=max(h["peak_angle_deg"] for h in hands),
        peak_jet_fraction=r["peak_jet_fraction"],
        half_pass=r.get("half", {}).get("strict_pass"),
    )
    return row


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=8)
    cli.add_argument("--archive", type=Path)
    cli.add_argument("--output", type=Path)
    cli.add_argument(
        "--input", type=Path, help="A JSON Experiment, written to a separate --output folder"
    )
    cli.add_argument("--only", nargs="+", choices=tuple(STUDY))
    cli.add_argument("--faults", action="store_true", help="Paired failures of high-use outlets")
    cli.add_argument("--refine", action="store_true", help="Repeat even failure controls at half step")
    cli.add_argument("--summarise", action="store_true")
    a = cli.parse_args()
    if a.input and (not a.output or a.only):
        cli.error("Supply --output and no --only with a custom trial")
    if a.faults and (a.input or a.only):
        cli.error("Use --faults without --input or --only")
    root = a.output or (OUT / "faults" if a.faults else OUT)
    root.mkdir(exist_ok=True, parents=True)
    cases = {"custom": json.loads(a.input.read_text())} if a.input else STUDY
    if a.faults:
        cases = FAULTS
        a.refine = True
    if not a.summarise:
        seq = [
            (k, v, root, a.archive, a.refine or k in REFINE)
            for k, v in cases.items()
            if not a.only or k in a.only
        ]
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(one, seq))
    rows = [
        summarise(name, json.loads((root / name / "result.json").read_text()))
        for name in cases
        if (root / name / "result.json").exists()
    ]
    write_rows("summary", rows, root)


if __name__ == "__main__":
    main()
