"""Exchange commands, not recorded poses, between antipodal closed-cycle tasks.

Reverse the block order and acceleration knots of the cheaper counterpart in each
pair whose scalar impulse differs by > 0.01 N s. All proposed transfers, including
those to the locked baseline, must pass both full MuJoCo integrations again.
"""

import argparse
from pathlib import Path

import numpy as np

from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.coupled.command import Program
from ambac.twin.control.economy.plant import TICKS
from ambac.twin.control.economy.shoot import validate
from ambac.twin.control.economy.verify import verify
from ambac.twin.control.gate import digest, file_digest, series_digest
from scripts.conference import fuel, fuel_audit, fuel_motion
from scripts.conference.media import pack, read

MINIMUM = 0.01


def invert(p):
    """For q(T)=q(0) and dq(T)=dq(0)=0, accelerate with a(T-t), not -a(T-t)."""
    if not np.array_equal(p.ticks, TICKS) or not np.array_equal(p.ticks, p.ticks[::-1]):
        raise ValueError("Unregistered clock")
    return Program(p.ticks[::-1].copy(), p.ddq[:, ::-1].copy(), p.levels[:, ::-1].copy())


def source():
    return {
        **fuel_audit.source(),
        "script": file_digest(Path(__file__)),
        "observations": file_digest(fuel_audit.RESULT),
        "csv": file_digest(fuel.TABLE),
    }


def menu(groups):
    tasks = {}
    for slot in fuel.designs():
        key, i, level = slot
        if level not in fuel.BASELINES:
            continue
        for role, record in fuel.selected(slot, groups[fuel.label(*slot)]):
            tasks[key, i, level, role] = record
    return tasks


def opposite(t):
    k, i, c, m = t
    if not 0 <= i < 26 or not np.allclose(DIRECTIONS[i], -DIRECTIONS[25 - i]):
        raise ValueError("Expected an opposite direction")
    return k, 25 - i, c, m


def impulse(record):
    return record["readings"][-1]["scalar_Ns"]


def offers(tasks):
    cases = [key for key, t in tasks.items() if impulse(t) - impulse(tasks[opposite(key)]) > MINIMUM]
    return sorted(cases, key=lambda t: impulse(tasks[opposite(t)]) - impulse(tasks[t]))


def tag(t):
    return fuel.label(*t[:3]) + "-" + t[3]


def context(t, programs):
    other = opposite(t)
    return dict(
        task=list(t),
        parent=list(other),
        source=source(),
        threshold_Ns=MINIMUM,
        direct=digest(programs[t]),
        reverse=digest(programs[other]),
    )


def physically_replay(t, tasks, groups):
    k, i, c, role = t
    other = opposite(t)
    a = fuel.checked((k, i, c), groups[fuel.label(k, i, c)])
    m = a.rig.m
    if any(
        np.any(x)
        for x in (m.dof_damping, m.dof_frictionloss, m.opt.gravity, m.opt.density, m.opt.viscosity)
    ):
        raise ValueError("Dissipative model or different gravity assumption")
    p = invert(Program.read(tasks[other]["commands"]))
    if invert(p).export() != tasks[other]["commands"]:
        raise ValueError("Reversal is not an involution")
    locked = role == "locked"
    validate(a, p, locked)
    result = dict(program=digest(p.export()))
    try:
        readings, z = verify(a, p, locked)
    except ArithmeticError as e:
        # A discretely feasible direct solution need not remain so when replayed.
        return result | dict(discard=str(e))
    progress, err = fuel_motion.progress(a, z, i)
    return result | dict(
        readings=readings, trace=series_digest(z), components_deg=progress[-1].tolist(), error_deg=err
    )


def check(t, tasks, doc):
    if not context(t, tasks).items() <= doc.items():
        raise ValueError("Inconsistent source program")
    other = opposite(t)
    p = invert(Program.read(tasks[other]["commands"]))
    if doc["program"] != digest(p.export()) or impulse(tasks[t]) - impulse(tasks[other]) <= MINIMUM:
        raise ValueError("Unmatched proposal")
    if doc.get("discard"):
        if any(k in doc for k in ("readings", "trace", "components_deg")):
            raise ValueError("Ambiguous outcome")
        return
    if (
        len(doc["trace"]) != 64
        or len(doc["readings"]) != 2
        or doc["error_deg"] > 0.0001
        or abs(sum(doc["components_deg"]) - 30) > 0.0011
    ):
        raise ValueError("Missing verified series")
    for hz, b in zip((1200, 2400), doc["readings"], strict=True):
        if not (
            b["time_s"] == 18
            and b["drift_s"] == 2
            and b["samples"] == 20 * hz + 1
            and abs(b["scalar_Ns"] - impulse(tasks[other])) < 1e-5
            and max(
                b[j]
                for j in ("return_deg", "error_deg", "rest_deg_s", "hold_rate_deg_s", "joint_drift_deg")
            )
            <= 0.001
            and max(b["P_error_Ns"], b["H_error_Nms"]) < 0.002
            and max(b["torque_frac"], b["speed_frac"]) <= 1.000001
            and b["jet_frac"] <= 0.990001
        ):
            raise ValueError("Inconsistent transfer")


def run(folder, start, stride):
    groups = fuel.documents()
    tasks = menu(groups)
    if not 0 <= start < stride:
        raise ValueError("Invalid worker")
    version = source()
    folder.mkdir(exist_ok=True, parents=True)
    for n, t in enumerate(offers(tasks)):
        if n % stride != start:
            continue
        dst = folder / (tag(t) + ".json")
        doc = read(dst) if dst.exists() else context(t, tasks) | physically_replay(t, tasks, groups)
        check(t, tasks, doc)
        if version != source():
            raise ValueError("Study version changed")
        if not dst.exists():
            part = dst.with_suffix(".part")
            pack(part, doc)
            part.replace(dst)
        print(n, tag(t), doc.get("discard", "passed"), flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--part", type=int, nargs=2, default=(0, 1))
    a = p.parse_args()
    run(a.folder, *a.part)
