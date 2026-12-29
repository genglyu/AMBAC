"""Probe the 26 directions using one thrust gain per vehicle learned on axis 8.

The proposal count and parameterization are not equal to the limb-only study.
Report the 18 s measurement separately. Never turn a failed attempt into a bound.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.authority import DIRECTIONS
from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.spline_clock import Curve
from ambac.twin.control.tracking import Candidate, Oriented, evaluate
from ambac.twin.design_data import ORDER
from ambac.twin.flight import PERIOD
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import ASSETS, DEADLINE, execute, load_case
from ambac.twin.ms_trim import FLIGHT
from ambac.twin.pace import Timed
from scripts.conference.media import OUT
from scripts.conference.powered import impulse

END = round(DEADLINE / PERIOD)
DATA = OUT / "data"


def read(p):
    return json.loads(p.read_text())


def gains():
    """Fastest verified nonzero fixed gain on the single development target."""
    pilot = read(DATA / "powered.json")["trials"]
    return {
        k: min(
            (r for r in pilot if r["vehicle"] == k and r["gain"] > 0),
            key=lambda r: r["refined"]["time_s"],
        )["gain"]
        for k in ORDER
    }


def passive(goal, record):
    """Use the selected full path and clock at a common duration."""
    k, i = record["vehicle"], record["axis"]
    controls = read(DATA / "shapes.json")["trajectories"][f"{k}-{i:02d}"]
    index = controls.pop("index")
    raw = sum((read(DATA / (p + ".json"))["results"] for p in ("sphere", "practice", "expanded")), [])[
        index
    ]
    if (
        not raw["passed"]
        or digest(controls) != raw["controls"]
        or raw["vehicle"] != k
        or raw["axis"] != i
    ):
        raise ValueError("Wrong turn")
    record.update(original_s=raw["time_s"], controls=raw["controls"])
    if not raw["on_time"]:
        record["omitted"] = "original_exceeds_deadline"
        return
    req, rig, ch, inv = initial(k + FLIGHT[k][0])
    req = replace(req, target=goal, bounds=dict(min_margin=0.01), search="spline")
    path = Curve(inv, goal, controls["offsets_rad"])
    dur = Timed(path, np.array(controls["clock_coefficients"]))
    motion = Oriented(dur, ch.x.R, ch.x.com)
    gap = req.craft.plant.clearance(path.shape(np.linspace(0, 1, 100 * len(path.controls) + 1))[0])
    proposal = Candidate(
        "ambac-spline", rig, motion, DEADLINE, 0, True, 12, dict(clearance_m=float(gap))
    )
    checks = []
    for fine in (False, True):
        try:
            row, z = evaluate(req, ch, proposal, fine=fine)
        except (ValueError, ArithmeticError) as e:
            record["reason"] = str(e)
            return
        if z["u"].any() or z["tau"][z["t"] >= DEADLINE - 1e-7].any():
            raise ArithmeticError("Thrust or driven coast")
        checks.append({k: row[k] for k in raw["refined"]})
    record["matched"] = checks


def active(folder, goal, record):
    key, index, gain = record["vehicle"], record["axis"], record["gain"]
    try:
        case = load_case(ASSETS, key, gain, target=goal)
    except (ArithmeticError, ValueError) as e:
        record["reason"] = str(e)
        return
    req, _, c = case
    if (goal.inv() * req.target).magnitude() > 1e-9 or c.passive:
        raise ValueError("Wrong orientation or controller")
    record["apertures"] = int(c.rig.usable.sum())
    history = record["attempts"] = []

    def attempt(ticks, res):
        length = round(ticks * PERIOD, 8)
        try:
            r = execute((case, ASSETS), key, gain, length, "flow", res, folder)
        except (ArithmeticError, ValueError, AssertionError) as e:
            if isinstance(e, AssertionError) and str(e) != "Hardware limit":
                raise
            history.append([ticks, res, str(e)])
            return None
        if r["hold_s"] < 2 - 1e-8 or r["fuel_kg"] <= 0 or r["error_deg"] > 0.001:
            raise ArithmeticError("Unverified coast or impulse")
        history.append([ticks, res, None])
        r = impulse(r)
        r["id"] = r["id"] + f"_axis{index:02d}"
        return r

    def check(ticks):
        a = attempt(ticks, 12)
        if a is None:
            return None
        b = attempt(ticks, 24)
        if b is None:
            return None
        if not all(
            np.isclose(a[k], b[k], rtol=1e-3, atol=1e-5) for k in ("scalar_Ns", "load", "work_kJ")
        ):
            history[-1][-1] = "resolution sensitivity"
            return None
        return [a, b]

    if gain:
        if np.max(abs(c.path.delta)) < 1e-8:
            record["reason"] = "no limb command"
            return
        matched = check(END)
        if matched is None:
            record["reason"] = "no matched witness"
            return
        record["matched"] = matched
    else:
        old = next(
            r
            for r in read(DATA / "jet_sphere.json")["results"]
            if (r["vehicle"], r["axis"]) == (key, index)
        )
        if not old["passed"] or old["apertures"] != record["apertures"]:
            raise ValueError("No prior 18 s witness")
        matched = old["readings"]
        record["jet_reference"] = digest(matched)
    lower, upper = 3, END
    while lower + 1 < upper:
        mid = (lower + upper) // 2
        if attempt(mid, 2) is not None:
            upper = mid
        else:
            lower = mid
    record["bracket_ticks"] = [lower, upper]
    for t in range(upper, min(upper + 5, END)):
        fine = check(t)
        if fine is not None:
            record["quick"] = fine
            return
    record["quick"] = matched
    record["fallback"] = upper < END


def run(task):
    folder, provenance, k, index, gain = task
    name = "limbs" if gain is None else ("hybrid" if gain else "jets")
    destination = folder / f"{name}-{k}-{index:02d}.json"
    n = DIRECTIONS[index]
    original = dict(mode=name, vehicle=k, axis=index, direction=n.tolist(), gain=gain, inputs=provenance)
    if destination.exists():
        r = read(destination)
        if any(r[key] != value for key, value in original.items()):
            raise ValueError("Stale record " + str(destination))
        return r
    result = dict(original)
    t = perf_counter()
    goal = Rotation.from_rotvec(n * np.pi / 6)
    if gain is None:
        passive(goal, result)
    else:
        active(folder, goal, result)
    result.update(wall_s=perf_counter() - t)
    write(destination, result)
    print(
        destination.stem,
        result.get("reason", result.get("omitted", "ok")),
        result["quick"][1]["time_s"] if "quick" in result else "-",
        round(result["wall_s"], 2),
        flush=True,
    )
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--directions", nargs="+", type=int, choices=range(26))
    p.add_argument("--only", nargs="+", choices=ORDER)
    p.add_argument("--mode", nargs="+", choices=["jets", "limbs", "hybrid"])
    a = p.parse_args()
    a.output.mkdir(exist_ok=True, parents=True)
    inputs = {
        source: file_digest(DATA / f"{source}.json")
        for source in ("sphere", "practice", "expanded", "shapes", "jet_sphere", "powered")
    }
    inputs.update(
        method=file_digest(Path(__file__)),
        comparison=file_digest(OUT.parents[1] / "ambac/twin/ms_comparison.py"),
    )
    chosen = gains()
    work = [
        (a.output, digest(inputs), k, i, {"limbs": None, "jets": 0.0, "hybrid": chosen[k]}[mode])
        for i in (a.directions or [8] + [i for i in range(26) if i != 8])
        for mode in (a.mode or ["jets", "hybrid", "limbs"])
        for k in (a.only or ORDER)
    ]
    with ProcessPoolExecutor(a.workers) as pool:
        outcomes = list(pool.map(run, work))
    result = dict(**inputs, gains=chosen, work=len(outcomes), matched_s=DEADLINE, results=outcomes)
    write(a.output / ("subset.json" if a.mode or a.directions or a.only else "envelope.json"), result)


if __name__ == "__main__":
    main()
