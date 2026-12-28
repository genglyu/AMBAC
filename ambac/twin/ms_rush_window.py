"""Change one control choice per dash and test both integration steps.

These are deterministic retimings of the turn, not command jitter. The
controller re-solves the angular momentum path, valve levels and blade
activation instant. Never rank an infeasible or intersecting trajectory.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .build import write
from .flight import PERIOD
from .ms_armed_mesh import Survey
from .ms_inputs import UNPACKED
from .ms_rush import CASES, OUT, SHOULDER, SIDE, fly, geometry, measure, release, run, variant_path
from .ms_rush_plan import rig, solve_trim
from .ms_rush_scores import PLANES, crossing, samples
from .ms_trials import read
from .state_study import write_rows

TICKS = (-3, -2, -1, 0, 1, 2, 3, 4, 6, 10)
GATES = {"both": SHOULDER + SIDE, "shoulder": SHOULDER, "outside": SIDE, "none": ()}


def variations():
    for name in ("oblique", "keep"):
        move = CASES[name]
        for tick in TICKS:
            yield replace(move, turn_s=round(move.turn_s + tick * PERIOD, 6)), tick, "default"
    for label, valves in GATES.items():
        yield replace(CASES["side"], closed=valves), 0, label


def trial(pair, plants, drive, trim, survey, move, dt):
    z0, early, q = release(pair, plants, move, dt)
    try:
        z, motor, ib, ic = fly(plants, drive, trim, move, dt, z0, q)
    except ValueError as exc:
        if str(exc) != "Infeasible jet demand":
            raise
        return {"status": "infeasible"}
    r = measure(pair, plants, drive, move, trim, z, motor, early, ib, ic, "hybrid")
    geom = geometry(pair, drive, z, r, survey)
    hit = geom["first_intersection"]
    if hit:
        return dict(status=hit["kind"], time_s=hit["time_s"], pair=hit["pair"])
    if not geom["strict_pass"]:
        return dict(status="limits", torque=r["peak_torque_ratio"], error_deg=r["error_deg"])
    gate = crossing(z, 60)
    return dict(
        status="clear",
        t60_s=gate["time_s"],
        cross_m=gate["cross_m"],
        fuel_kg=gate["fuel_kg"],
        work_kJ=gate["work_kJ"],
        turn_fuel_kg=r["turn_fuel_kg"],
        torque=r["peak_torque_ratio"],
        rate=r["peak_joint_rate_ratio"],
        error_deg=r["error_deg"],
        blade_error_deg=r["blade_error_deg"],
    )


def test_one(job):
    move, tick, gate, archive = job
    with TemporaryDirectory() as dest:
        pair, plants, drive = rig(Path(dest), retain=move.retain)
        trim = solve_trim(pair[0 if move.retain else 1], plants[1], drive)
        survey = Survey(archive, "rifle", pair[0], plants[0])
        a, b = (trial(pair, plants, drive, trim, survey, move, dt) for dt in (0.002, 0.001))
    row = dict(name=move.name, ticks=tick, turn_s=move.turn_s, gate=gate, coarse=a["status"], **b)
    if a["status"] != b["status"] or a.get("pair") != b.get("pair"):
        raise ArithmeticError((move, a, b))
    if b["status"] == "clear":
        row["time_diff_s"] = abs(a["t60_s"] - b["t60_s"])
        row["fuel_diff_kg"] = abs(a["fuel_kg"] - b["fuel_kg"])
        if row["time_diff_s"] > 2e-5 or row["fuel_diff_kg"] > 0.01:
            raise ArithmeticError(row)
    print(move.name, move.turn_s, gate, row["status"], row.get("t60_s", row.get("pair")), flush=True)
    return row


def replay(job):
    """Reproduce each accepted non-default timing in the normal export path."""
    item, folder, source = job
    move = replace(CASES[item["name"]], turn_s=item["turn_s"])
    dest = variant_path(folder, move)
    a, b = run(move, dest, source, compare=False)
    if not a["strict_pass"] or not b["strict_pass"]:
        raise ArithmeticError(f"Retiming failed independent replay at {dest}")
    np.testing.assert_allclose(b["t60_s"], item["t60_s"], atol=1e-8, rtol=0)
    with np.load(dest / "flight.npz") as z:
        values = [crossing(z, d) for d in PLANES]
        refs = samples(z, a)
    for row in values:
        if abs(row["time_s"] - b[f"t{row['distance_m']}_s"]) > 2e-5:
            raise ArithmeticError("Retimed first passage has not converged")
    print(dest.name, round(b["t60_s"], 4), flush=True)
    return dict(id=dest.name, name=move.name, turn_s=move.turn_s, rows=values), refs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, default=UNPACKED)
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--replay-only", action="store_true", help="Reuse a completed window.json sweep")
    opt = parser.parse_args()
    opt.output.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(opt.workers) as pool:
        if opt.replay_only:
            rows = read(opt.output / "window.json")
        else:
            rows = list(pool.map(test_one, [(*params, opt.archive) for params in variations()]))
            write_rows("window", rows, opt.output)
        jobs = [(r, opt.output, opt.archive) for r in rows if r["ticks"] and r["status"] == "clear"]
        catalog, snapshots = zip(*pool.map(replay, jobs), strict=True)
    write(opt.output / "retimed/catalog.json", catalog)
    write(
        opt.output / "retimed/samples.json",
        {c["id"]: s for c, s in zip(catalog, snapshots, strict=True)},
    )


if __name__ == "__main__":
    main()
