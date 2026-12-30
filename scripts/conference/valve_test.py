"""Ablate thrust at fixed joint reference and cutoff on the same physical task."""

import argparse
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.control.coupled.command import Program, Reference, verify
from ambac.twin.control.coupled.correct import close
from ambac.twin.control.coupled.dynamics import body, fdyn
from ambac.twin.control.coupled.transcribe import Proposal
from ambac.twin.control.gate import digest
from ambac.twin.design_data import ORDER
from ambac.twin.flight import PERIOD, flight
from scripts.conference import direct_records as dr
from scripts.conference.media import OUT, pack, read


def disabled(source, res):
    _, key, i, _ = dr.code(source)
    req, ch, craft = dr.case(key, i)
    plan = Program.read(source["commands"])
    joint = replace(plan, levels=np.zeros_like(plan.levels))
    joint.validate(craft.rig, "limbs")
    motion = Reference(joint, ch, req.target)
    z, checks = flight(
        craft.rig,
        motion,
        joint.seconds,
        resolution=res,
        settle=0,
        preload=ch.x.load,
        passive=True,
    )
    coast = z["t"] >= joint.seconds - 1.0e-8
    err = np.rad2deg(
        (req.target.inv() * Rotation.from_quat(z["qpos"][coast, 3:7], scalar_first=True)).magnitude()
    )
    if z["u"].any() or z["tau"][coast].any() or checks["drift_s"] < 2 - 1e-8:
        raise ValueError("Missing passive coast")
    return dict(
        error_deg=float(err.max()),
        **{
            k: checks[k]
            for k in (
                "total_s",
                "step_s",
                "joint_error_deg",
                "hold_rate_deg_s",
                "work_kJ",
                "peak_power_kW",
                "speed_frac",
                "torque_frac",
            )
        },
    )


def adjust(source):
    _, key, i, _ = dr.code(source)
    req, ch, craft = case = dr.case(key, i)
    r = craft.rig
    p = Program.read(source["commands"])
    base = Reference(p, ch, req.target)
    ids = np.zeros(0, dtype=int)
    f = fdyn(body(r, ids), r.m.nu, 0)
    plan = Proposal(
        base.q.T,
        base.v.T,
        p.ddq,
        np.empty((0, len(p.ticks) + 1)),
        p.levels[ids],
        p.ticks * PERIOD,
    )
    corrected, errors = close(plan, req.target, r, ids, f)
    joint = Program.from_proposal(corrected, r, ids)
    cap = source["settings"]["power_kw"]
    readings, z = verify(key, case, "limbs", joint, power_kw=cap)
    mask = z["t"] < joint.seconds
    reference = base.sample(z["t"][mask], joint.seconds)
    change = np.max(np.abs(z["qpos"][mask, 7:] - reference.q))
    return dict(
        residuals=errors,
        max_change_deg=float(np.rad2deg(change)),
        readings=readings,
        commands=joint.export(),
    )


def ideal(source, resolution=160):
    """Required moments for exact tracking with valves shut, before enforcing limits."""
    from ambac.spatial import integrate
    from ambac.twin.control.repath import reaction

    _, key, i, _ = dr.code(source)
    req, ch, craft = dr.case(key, i)
    rig = craft.rig
    p = Program.read(source["commands"])
    joints = Reference(p, ch, req.target)
    count = int(p.ticks.sum()) * resolution
    times = np.linspace(0, p.seconds, count + 1)
    ref = joints.sample(times, p.seconds)
    fun = body(rig, np.array([], int))
    react = reaction(rig.m)
    peak = 0
    velocities = []
    for start in range(0, len(times), 256):
        sl = slice(start, start + 256)
        q, v, a = (s[sl].T for s in (ref.q, ref.dq, ref.ddq))
        n = q.shape[1]
        w = react.map(n)(q, v)[0]
        velocities.append(np.array(w).T)
        torques = np.array(fun.map(n)(q, v, a, w, np.zeros((0, n)))[2])
        peak = max(peak, float(np.max(abs(torques) / rig.effort[:, None])))
    goal = integrate(np.vstack(velocities) * p.seconds)
    return dict(
        samples=count + 1,
        error_deg=float(np.rad2deg((req.target.inv() * goal).magnitude())),
        torque_frac=peak,
    )


def compare(source):
    group, key, i, mode = dr.code(source)
    if mode != "both" or not source["passed"]:
        raise ValueError("Expected verified joint optimization")
    off = []
    for resolution in (12, 24):
        try:
            off.append(disabled(source, resolution))
        except (ArithmeticError, AssertionError) as exc:
            if isinstance(exc, AssertionError) and str(exc) != "Hardware limit":
                raise
            off.append(dict(failure=str(exc), resolution=resolution))
    row = dict(
        vehicle=key,
        axis=i,
        group=group,
        source=digest(source),
        on=source["readings"],
        off=off,
        power_kw=source["settings"]["power_kw"],
    )
    if any("failure" in v for v in off):
        row["ideal_tracking"] = ideal(source)
        row["off_failed"] = row["reason"] = "No valid passive forward tracking"
        return row
    if max(abs(off[0][k] - off[1][k]) for k in ("error_deg", "work_kJ")) > 0.1:
        raise ArithmeticError("Inconsistent counterfactual integration")
    if max(v["error_deg"] for v in off) <= 0.001:
        plan = Program.read(source["commands"])
        joint = replace(plan, levels=np.zeros_like(plan.levels))
        try:
            row["off_verified"], _ = verify(
                key, dr.case(key, i), "limbs", joint, power_kw=row["power_kw"]
            )
        except (ArithmeticError, ValueError) as exc:
            row["off_failed"] = str(exc)
    else:
        row["off_failed"] = "Coast orientation"
    if max(v["error_deg"] for v in off) <= 0.1:
        try:
            row["repair"] = adjust(source)
        except (ArithmeticError, ValueError, AssertionError) as e:
            if isinstance(e, AssertionError) and str(e) != "Hardware limit":
                raise
            row["reason"] = str(e)
    else:
        row["reason"] = "Exceeds 0.1 degree local correction region"
    return row


PATH = OUT / "data/valve_test.json"


def eligible(row):
    group, key, i, mode = dr.code(row)
    return (
        row["passed"]
        and mode == "both"
        and not row["settings"]["relaxed"]
        and (key in ORDER[:2] or i == 8)
    )


def counterpart(source, result, *, repair):
    if repair:
        measurements = result["repair"]["readings"]
        commands = result["repair"]["commands"]
    else:
        measurements = result["off_verified"]
        p = Program.read(source["commands"])
        commands = replace(p, levels=np.zeros_like(p.levels)).export()
    row = dict(
        source, settings=dict(source["settings"], mode="limbs"), commands=commands, readings=measurements
    )
    if row["commands"]["ticks"] != source["commands"]["ticks"]:
        raise ValueError("Changed clock during the shutoff experiment")
    dr.program_checks(row)
    row["study"] = ("repair-" if repair else "off-") + source["study"]
    return row


def check(source, record):
    group, key, index, _ = dr.code(source)
    if (
        not eligible(source)
        or record["source"] != digest(source)
        or record["on"] != source["readings"]
        or record["power_kw"] != source["settings"]["power_kw"]
        or record["axis"] != index
        or record["group"] != group
        or record["vehicle"] != key
        or len(record["off"]) != 2
        or ("off_verified" in record) == ("off_failed" in record)
        or ("repair" in record) == ("reason" in record)
    ):
        raise ValueError("Unpaired ablation")
    if "off_verified" in record:
        off = counterpart(source, record, repair=False)
        for v, y in zip(record["off"], off["readings"], strict=True):
            if not all(abs(v[k] - y[k]) < 1.0e-7 for k in ("error_deg", "work_kJ", "peak_power_kW")):
                raise ValueError("Failed to reproduce an unpowered command")
    if "repair" in record:
        if any("failure" in v or v["error_deg"] > 0.1 for v in record["off"]):
            raise ValueError("Wrong local correction region")
        counterpart(source, record, repair=True)


def selected(trials):
    return sorted([r for r in trials if eligible(r)], key=dr.code)


def load(trials):
    data = read(PATH)
    if data["checksum"] != digest(data["trials"]):
        raise ValueError("Changed valve results")
    for source, row in zip(selected(trials), data["trials"], strict=True):
        check(source, row)
    return data["trials"]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--working", type=Path)
    p.add_argument("--shard", type=int, nargs=2, metavar=("INDEX", "TOTAL"))
    p.add_argument("--collect", action="store_true")
    args = p.parse_args()
    if args.working:
        if args.collect:
            raise ValueError("Collect only after both cohorts are complete")
        from scripts.conference.renewed import check as validate

        supplemental = [read(path) for path in args.working.glob("*/*-both.json")]
        for record in supplemental:
            validate(dr.code(record), record)
    else:
        from scripts.conference.renewed import load as renewed

        supplemental = renewed()
    inputs = dr.load() + supplemental
    group = selected(inputs)
    if args.shard:
        i, n = args.shard
        if not 0 <= i < n or args.collect:
            raise ValueError("Invalid shard")
        group = group[i::n]
    rows = []
    for source in group:
        slot = dr.identifier(dr.code(source))
        file = args.folder / (slot + ".json")
        if file.is_file():
            row = read(file)
        else:
            row = compare(source)
            check(source, row)
            pack(file, row)
            print(
                slot,
                row["off"][-1].get("error_deg", "tracking failed"),
                "off_verified" in row,
                "repair" in row,
                flush=True,
            )
        check(source, row)
        rows.append(row)
    if args.collect:
        pack(PATH, dict(trials=rows, checksum=digest(rows)))
        load(inputs)
        print(
            "sources",
            len(rows),
            "off",
            sum("off_verified" in r for r in rows),
            "corrected",
            sum("repair" in r for r in rows),
        )


if __name__ == "__main__":
    main()
