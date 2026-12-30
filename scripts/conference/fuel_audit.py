"""Reintegrate the published programs, reconstruct each angular-rate term, then sum along the target axis."""

import argparse
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import digest, file_digest, series_digest
from scripts.conference import fuel, fuel_motion
from scripts.conference.media import OUT, pack, read

RESULT = OUT / "data" / "fuel_audit.json"


def source():
    return dict(
        summary=file_digest(fuel.SUMMARY),
        reader=file_digest(Path(fuel.__file__)),
        progress=file_digest(Path(fuel_motion.__file__)),
        verification=file_digest(Path(__file__)),
    )


def measure(a, slot, role, candidate):
    z = fuel.check_program(a, role == "locked", candidate, replay=True)
    progress, discrepancy = fuel_motion.progress(a, z, slot[1])
    # Allow the simulated orientation tolerance. The decomposition itself is tighter.
    end = progress[-1]
    drift = float(np.max(abs(z["qvel"][z["t"] >= 18 - 1e-8, -3:])))
    if (
        not np.isfinite(progress).all()
        or (role == "locked" and np.max(abs(progress[:, 0])) > 1e-5)
        or (slot[2] == "fixed" and np.max(abs(progress[:, 1])) > 1e-5)
        or drift > np.deg2rad(0.001)
        or abs(end.sum() - 30) > 0.0011
    ):
        raise ValueError("Inconsistent term, angle, or terminal motion")
    trace = series_digest(z)
    command = digest(candidate["commands"])
    if slot[1:] == (8, "rated"):
        clip = read(OUT / f"replay/fuel-{slot[0]}.json")[role]
        if (
            clip["summary"]["command"] != command
            or clip["summary"]["trace"] != trace
            or not np.allclose(clip["progress_deg"], progress[::48], atol=1e-6, rtol=0)
        ):
            raise ValueError("Media and physical trajectory disagree")
    return dict(
        trial=fuel.label(*slot),
        arm=role,
        program=command,
        trace=trace,
        measurements=digest(candidate["readings"]),
        components_deg=end.tolist(),
        minimum_deg=progress.min(axis=0).tolist(),
        maximum_deg=progress.max(axis=0).tolist(),
        sum_error_deg=discrepancy,
        wheel_drift_deg_s=float(np.rad2deg(drift)),
    )


def select(groups):
    for slot in fuel.designs():
        runs = groups[fuel.label(*slot)]
        for role, trial in fuel.selected(slot, runs):
            yield slot, role, trial


def run(dest, part):
    start, stride = part
    if not 0 <= start < stride:
        raise ValueError("Invalid worker")
    inputs = source()
    groups = fuel.documents()
    dest.mkdir(exist_ok=True, parents=True)
    for i, (slot, role, trial) in enumerate(select(groups)):
        if i % stride != start:
            continue
        f = dest / (fuel.label(*slot) + "-" + role + ".json")
        a = fuel.checked(slot, groups[fuel.label(*slot)])
        if f.exists():
            sample = read(f)
            if sample["source"] != inputs or sample["program"] != digest(trial["commands"]):
                raise ValueError("A cached program or source changed")
        else:
            result = measure(a, slot, role, trial)
            tmp = f.with_suffix(".part")
            pack(tmp, result | dict(source=inputs))
            tmp.replace(f)
        print(i, role, *slot, flush=True)
    if inputs != source():
        raise ValueError("Change in provenance")


def summary(dest=None):
    inputs = source()
    groups = fuel.documents()
    if dest is None:
        doc = read(RESULT)
        stored = iter(doc["results"])
    rows = []
    for slot, role, trial in select(groups):
        name = fuel.label(*slot)
        if dest is not None:
            r = read(dest / (name + "-" + role + ".json"))
            if r.pop("source") != inputs:
                raise ValueError("Wrong replay source")
        else:
            r = next(stored)
        p = np.array(r["components_deg"])
        if (
            r["trial"] != name
            or r["arm"] != role
            or r["program"] != digest(trial["commands"])
            or r["measurements"] != digest(trial["readings"])
            or len(r["trace"]) != 64
            or r["sum_error_deg"] > 0.0001
            or r["wheel_drift_deg_s"] > 0.001
            or p.shape != (3,)
            or abs(sum(p) - 30) > 0.0011
        ):
            raise ValueError("Replay does not match selection")
        rows.append(r)
    data = dict(
        source=inputs,
        results=rows,
        replays=len(rows),
        resolutions=[1200, 2400],
        maximum_error_deg=max(r["sum_error_deg"] for r in rows),
        maximum_drift_deg_s=max(r["wheel_drift_deg_s"] for r in rows),
    )
    if dest is not None:
        pack(RESULT, data)
    elif data != doc:
        raise ValueError("Replay summary differs")
    return data


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    cmds = p.add_mutually_exclusive_group(required=True)
    cmds.add_argument("--run", type=Path)
    cmds.add_argument("--collect", type=Path)
    cmds.add_argument("--check", action="store_true")
    p.add_argument("--part", nargs=2, type=int, default=(0, 1))
    args = p.parse_args()
    if args.run:
        run(args.run, args.part)
    else:
        result = summary(args.collect)
        print(result["replays"], result["maximum_error_deg"], result["maximum_drift_deg_s"])
