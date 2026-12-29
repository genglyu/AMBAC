"""Probe faster clocks for each previously verified fixed-geometry thrust gain.

Only a search bracket, not a monotonicity assumption for the physics: every
reported candidate must independently pass the complete registered test
at both 1/1200 s and 1/2400 s. Preserve every rejected attempt.
"""

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.common import G0, ISP
from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from ambac.twin.flight import PERIOD
from ambac.twin.ms_comparison import ASSETS, DEADLINE, DEFAULT, execute, load_case
from ambac.twin.ms_propulsion import Engine


def sources():
    with (DEFAULT / "verified.csv").open() as source:
        rows = list(csv.DictReader(source))
    valid = {}
    for row in rows:
        if row["policy"] != "flow" or row["vehicle"] not in ORDER:
            continue
        key = row["vehicle"], float(row["gain"])
        if key not in valid or float(row["time_s"]) < float(valid[key]["time_s"]):
            valid[key] = row
    return valid


def impulse(row):
    # Native metering uses ISP, reported propellant uses the film's convention.
    scalar = row["fuel_kg"] * (G0 * ISP)
    return row | dict(scalar_Ns=scalar, kg_2000=Engine().kilograms(scalar))


def refine(arg):
    folder, (key, gain), old = arg
    task = load_case(ASSETS, key, gain)
    history = []

    def attempt(ticks, resolution, save=False):
        time = round(ticks * PERIOD, 6)
        try:
            r = execute((task, ASSETS), key, gain, time, "flow", resolution, folder, save)
        except (ValueError, ArithmeticError, AssertionError) as exc:
            if isinstance(exc, AssertionError) and str(exc) != "Hardware limit":
                raise
            history.append(dict(ticks=ticks, resolution=resolution, accepted=False, reason=str(exc)))
            return None
        history.append(dict(ticks=ticks, resolution=resolution, accepted=True))
        if r["hold_s"] < 2 - 1e-8 or r["fuel_kg"] <= 0 or r["error_deg"] > 0.001:
            raise ArithmeticError("Unverified coast or thrust")
        return impulse(r)

    original = round(float(old["time_s"]) / PERIOD)
    lower, upper = 3, original
    while lower + 1 < upper:
        mid = (lower + upper) // 2
        if attempt(mid, 2) is not None:
            upper = mid
        else:
            lower = mid
    for count in range(upper, min(round(DEADLINE / PERIOD), original + 3) + 1):
        a = attempt(count, 12)
        if not a:
            continue
        b = attempt(count, 24, True)
        if not b:
            continue
        checks = ("scalar_Ns", "load", "work_kJ")
        if not all(np.isclose(a[k], b[k], rtol=1e-3, atol=1e-5) for k in checks):
            history[-1]["reason"] = "resolution sensitivity"
            continue
        trace = folder / (b["id"] + ".npz")
        with np.load(trace) as z:
            scalar = np.sum(z["u"][:-1]) * 0.01
            rotation = np.max(np.rad2deg(np.linalg.norm(z["qvel"][:, 3:6], axis=1)))
            if not np.isclose(scalar, b["scalar_Ns"], rtol=1e-6) or (
                (gain == 0) != (b["delta_joint_deg"] < 1e-6)
            ):
                raise ValueError(f"Impulse or gain mismatch for {key} {b}: {scalar}")
        result = dict(
            vehicle=key,
            gain=gain,
            previous=old["id"],
            previous_s=float(old["time_s"]),
            lower_tick=lower,
            attempts=history,
            nominal=a,
            refined=b,
            peak_hull_rate_deg_s=float(rotation),
            record=file_digest(trace),
        )
        write(folder / (b["id"] + ".json"), result)
        print(key, gain, old["time_s"], b["time_s"], b["kg_2000"], flush=True)
        return result
    raise ValueError(f"No validated witness for {key}, {gain}: {history}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--only", nargs="+", choices=ORDER)
    a = p.parse_args()
    a.output.mkdir(parents=True)
    jobs = [(a.output, k, row) for k, row in sources().items() if not a.only or k[0] in a.only]
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(refine, jobs))
    write(
        a.output / "powered.json",
        dict(
            method=file_digest(Path(__file__)),
            source=file_digest(DEFAULT / "verified.csv"),
            isp_s=Engine().isp_s,
            native_isp_s=ISP,
            seconds_per_tick=PERIOD,
            trials=rows,
        ),
    )


if __name__ == "__main__":
    main()
