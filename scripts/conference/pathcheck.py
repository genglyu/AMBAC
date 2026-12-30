"""Re-evaluate every legacy passive path against the same COM condition as the new solver."""

import argparse
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.spline_clock import Curve
from ambac.twin.control.tracking import Candidate, Oriented, evaluate
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_trim import FLIGHT
from ambac.twin.pace import Timed
from scripts.conference.atlas_data import check_pair, collect
from scripts.conference.media import OUT, pack, read

DATA = OUT / "data"
PATH = DATA / "pathcheck.json"


@lru_cache(maxsize=1)
def tasks():
    atlas = collect()
    paths = read(DATA / "shapes.json")["trajectories"]
    raw = [
        r
        for name in ("sphere", "practice", "expanded")
        for r in read(DATA / (name + ".json"))["results"]
    ]
    result = {}
    for key, group in atlas["vehicles"].items():
        for entry in group:
            i, tag = entry["axis"], entry["code"]
            params = paths[tag].copy()
            idx = params.pop("index")
            src = raw[idx]
            if (
                digest(params) != src["controls"]
                or entry["witness"] != idx
                or src["vehicle"] != key
                or src["axis"] != i
            ):
                raise ValueError("Mismatched source")
            result[tag] = key, i, entry["limbs"]["quick"]["ticks"], params, src
    return result


def check(label, output):
    key, i, ticks, params, src = tasks()[label]
    if (
        output["code"] != label
        or output["ticks"] != ticks
        or output["source"] != digest(src)
        or output["shape"] != digest(params)
        or len(output["readings"]) != 2
    ):
        raise ValueError("Different path")
    for r, name, hz in zip(output["readings"], ("nominal", "refined"), (1200, 2400), strict=True):
        if (
            not 0 <= r["max_com_m"] <= 0.0001
            or not np.isclose(r["step_s"], 1 / hz, atol=1e-12, rtol=0)
            or r["samples"] != 1 + (ticks + 50) * (hz // 25)
            or not 0 <= r["max_discrepancy"] < 1e-6
            or not np.isclose(r["peak_power_kW"], src[name]["peak_power_kW"], atol=1e-7, rtol=1e-8)
        ):
            raise ValueError("Unverified COM path or clock")


def verify(label):
    key, i, ticks, params, src = tasks()[label]
    target = Rotation.from_rotvec(DIRECTIONS[i] * np.pi / 6)
    job, rig, ch, inv = initial(key + FLIGHT[key][0])
    job = replace(job, target=target, bounds=dict(min_margin=0.01), search="spline")
    curve = Curve(inv, target, params["offsets_rad"])
    timed = Timed(curve, np.asarray(params["clock_coefficients"]))
    if not np.isclose(timed.seconds() * 25, ticks, rtol=0, atol=1e-7):
        raise ArithmeticError("Inconsistent integral")
    c = Candidate("ambac-spline", rig, Oriented(timed, ch.x.R, ch.x.com), src["time_s"], 0, True, 12, {})
    readings = []
    pair = []
    for fine in (False, True):
        row, z = evaluate(job, ch, c, fine=fine)
        measured = float(np.linalg.norm(z["com"] - ch.x.com, axis=1).max())
        expect = src["refined" if fine else "nominal"]
        row["clearance_m"] = job.craft.plant.clearance(
            curve.shape(np.linspace(0, 1, 100 * len(curve.controls) + 1))[0]
        )
        if (
            z["u"].any()
            or z["tau"][z["t"] >= c.T - 1e-7].any()
            or not np.isclose(row["time_s"] * 25, ticks)
        ):
            raise ValueError("Unexpected thrust, coast forces or clock")
        readings.append(
            dict(
                max_com_m=measured,
                samples=len(z["t"]),
                step_s=row["step_s"],
                peak_power_kW=row["peak_power_kW"],
                max_discrepancy=float(max(abs(row[k] - v) for k, v in expect.items())),
            )
        )
        pair.append(row)
    check_pair(pair, ticks, limb=True)
    entry = dict(code=label, source=digest(src), shape=digest(params), ticks=ticks, readings=readings)
    check(label, entry)
    return entry


def load():
    archive = read(PATH)
    if archive["program"] != file_digest(Path(__file__)) or archive["checksum"] != digest(
        archive["results"]
    ):
        raise ValueError("Changed paths")
    for label, row in zip(tasks(), archive["results"], strict=True):
        check(label, row)
    return archive["results"]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("labels", nargs="*")
    p.add_argument("--collect", action="store_true")
    p.add_argument("--verify", action="store_true")
    args = p.parse_args()
    folder = args.folder
    if args.collect:
        items = [read(folder / (label + ".json")) for label in tasks()]
        for label, row in zip(tasks(), items, strict=True):
            check(label, row)
        pack(PATH, dict(program=file_digest(Path(__file__)), checksum=digest(items), results=items))
    if args.collect or args.verify:
        items = load()
        print(len(items), max(r["max_com_m"] for pair in items for r in pair["readings"]))
    else:
        folder.mkdir(parents=True, exist_ok=True)
        for label in args.labels or tasks():
            if label not in tasks():
                raise ValueError("Unregistered task")
            path = folder / (label + ".json")
            if path.exists():
                check(label, read(path))
                continue
            record = verify(label)
            pack(path, record)
            print(label, record["ticks"], record["readings"][-1]["max_com_m"], flush=True)


if __name__ == "__main__":
    main()
