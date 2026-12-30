"""Combine accepted matched-time controls. Preserve every rejected and superseded trial."""

import argparse
import csv
import gzip
import json
from collections import Counter
from functools import lru_cache
from pathlib import Path

import numpy as np

from ambac.twin.common import G0
from ambac.twin.control.coupled.command import Program
from ambac.twin.control.economy.plant import HORIZON, TICKS
from ambac.twin.control.economy.shoot import validate
from ambac.twin.control.economy.verify import verify
from ambac.twin.control.gate import digest, encode, file_digest
from ambac.twin.design_data import ORDER
from ambac.twin.flight import PERIOD
from ambac.twin.ms_comparison import scenario
from scripts.conference import economy, economy_follow
from scripts.conference.media import OUT, pack, read

DATA = OUT / "data" / "fuel"
SUMMARY = OUT / "data" / "fuel.json"
TABLE = OUT / "fuel.csv"
SCHEMA = "ambac.economy/1"
BASELINES = ("fixed", "rated")
ROLES = ("locked", "active")


def designs():
    for name in (*BASELINES, "generous"):
        for key in ORDER:
            for i in [8] if name == "generous" else range(26):
                yield key, i, name


def label(key, i, study):
    return f"{study}-{key}-{i:02}"


@lru_cache(maxsize=20)
def assembly(key, i, study):
    return economy.header(key, i, study)


def check_program(a, locked, trial, *, replay=False):
    reads = trial["readings"]
    if not trial["attempts"] or not trial["wall_s"] > 0:
        raise ValueError("Missing solve")
    if reads is None:
        if trial["commands"] is not None or any(not r.get("discard") for r in trial["attempts"]):
            raise ValueError("Ambiguous rejection")
        return None
    if len(reads) != 2 or trial["attempts"][-1].get("discard"):
        raise ValueError("Unverified control")
    p = Program.read(trial["commands"])
    validate(a, p, locked)
    ns = p.levels @ (PERIOD * p.ticks)
    impulse = float(ns.sum())
    for rate, r in zip([1200, 2400], reads, strict=True):
        if (
            r["time_s"] != HORIZON
            or abs(r["drift_s"] - 2) > 1e-8
            or abs(r["step_s"] - 1 / rate) > 1e-12
            or r["samples"] != 1 + 20 * rate
            or not all(np.isfinite(v) and v >= 0 for v in r.values())
            or not np.allclose(
                [r["scalar_Ns"], r["kg_2000"] * 2000 * G0, r["rcs_Ns"], r["peak_thrust_N"]],
                [impulse, impulse, ns[a.rig.aux].sum(), p.levels.sum(0).max()],
                atol=1e-7,
                rtol=1e-8,
            )
            or max(
                r[k]
                for k in ("error_deg", "return_deg", "rest_deg_s", "hold_rate_deg_s", "joint_drift_deg")
            )
            > 0.001
            or max(r["H_error_Nms"], r["P_error_Ns"]) > 0.002
            or max(r["hold_error_m"], r["path_error_m"]) > 1e-4
            or r["hold_speed_m_s"] > 1e-5
            or max(r[k] for k in ("wheel_torque_use", "wheel_use", "torque_frac", "speed_frac"))
            > 1.000001
            or r["reserve"] < 0.01 - 1e-6
            or r["jet_frac"] > 0.990001
            or r["peak_thrust_N"] > scenario(a.name)[2] * G0 + 0.001
            or (locked and r["sweep_deg"] > 1e-6)
            or (not locked and r["sweep_deg"] <= 1e-6)
            or (not a.fraction and r["wheel_use"] > 1e-8)
        ):
            raise ValueError("Hardware, impulse, return, drift, or clock changed")
    if not all(
        np.isclose(reads[0][k], reads[1][k], rtol=1e-3, atol=1e-5)
        for k in ("scalar_Ns", "work_kJ", "torque_frac", "sweep_deg")
    ):
        raise ValueError("Resolution disagreement")
    if replay:
        again, z = verify(a, p, locked)
        for r, other in zip(reads, again, strict=True):
            if set(r) != set(other) or not all(
                np.isclose(v, other[k], rtol=1e-7, atol=1e-8) for k, v in r.items()
            ):
                raise ValueError("Forward dynamics mismatch")
        return z
    return None


def phases(parent, slot):
    key, i, study = slot
    sample = label(*slot) + ".json"
    one = parent / "fuel1" / sample
    second = parent / "fuel2" / sample
    old = read(one)
    a, _ = assembly(*slot)
    if study != "generous" and list(economy_follow.plans(a, old)):
        return [old, read(second)]
    return [old]


def checked(slot, runs):
    key, i, study = slot
    a, current = assembly(*slot)
    old = runs[0]
    if not (current | dict(sources=economy_follow.FIRST)).items() <= old.items():
        raise ValueError("Initial context mismatch")
    compared = study != "generous"
    roles = list(ROLES if compared else ROLES[:1])
    plan = dict(economy_follow.plans(a, old)) if compared else {}
    if len(runs) != 1 + bool(plan):
        raise ValueError("Missing follow-up")
    if plan:
        follow = runs[1]
        provenance = current | dict(
            script=file_digest(Path(economy_follow.__file__)),
            previous=digest(old),
            original=economy_follow.INITIAL,
        )
        if not provenance.items() <= follow.items() or any(
            follow[k]["options"] != v for k, v in plan.items()
        ):
            raise ValueError("Changed follow-up")
    for j, trial in enumerate(runs):
        selected = roles if not j else list(plan)
        if set(trial).intersection(ROLES) != set(selected):
            raise ValueError("Missing branch")
        for role in selected:
            check_program(a, role == "locked", trial[role])
    return a


def pick(runs, role):
    available = [
        (p[role]["readings"][-1]["scalar_Ns"], j)
        for j, p in enumerate(runs)
        if role in p and p[role]["readings"]
    ]
    return min(available)[1] if available else None


def compare(slot, runs):
    key, i, study = slot
    locked = pick(runs, "locked")
    if locked is None:
        raise ValueError("Unresolved conventional comparator")
    active = pick(runs, "active")
    observed = runs[locked]["locked"]["readings"][-1]
    proposed = runs[active]["active"]["readings"][-1] if active is not None else None
    base = observed["scalar_Ns"]
    unused = study == "generous"
    if unused != (base == 0) or (unused and proposed):
        raise ValueError("Unexpected conventional cost")
    tolerance = max(1e-2, base * 1e-6)
    use = bool(proposed and proposed["scalar_Ns"] < base - tolerance)
    chosen = proposed if use else observed
    after = chosen["scalar_Ns"]
    return dict(
        trial=label(*slot),
        vehicle=key,
        axis=i,
        capacity=study,
        seconds=HORIZON,
        locked_round=locked + 1,
        active_round=active + 1 if active is not None else None,
        result="wheel_only"
        if unused
        else "combined"
        if use
        else "not_found"
        if not proposed
        else "keep_locked",
        baseline_Ns=base,
        motion_Ns=proposed["scalar_Ns"] if proposed else None,
        selected_Ns=after,
        saved_Ns=base - after,
        saving_pct=100 * (base - after) / base if base else None,
        base_aux_Ns=observed["rcs_Ns"],
        selected_aux_Ns=chosen["rcs_Ns"],
        base_work_kJ=observed["work_kJ"],
        selected_work_kJ=chosen["work_kJ"],
        base_peak_kW=observed["peak_power_kW"],
        selected_peak_kW=chosen["peak_power_kW"],
        base_wheel=observed["wheel_use"],
        selected_wheel=chosen["wheel_use"],
        sweep_deg=chosen["sweep_deg"],
        remaining_error_deg=chosen["error_deg"],
        return_deg=chosen["return_deg"],
        rest_deg_s=chosen["rest_deg_s"],
    )


def selected(slot, runs):
    r = compare(slot, runs)
    yield "locked", runs[r["locked_round"] - 1]["locked"]
    if r["result"] == "combined":
        yield "active", runs[r["active_round"] - 1]["active"]


def series(rows):
    out = {}
    for k in [
        "baseline_Ns",
        "selected_Ns",
        "saved_Ns",
        "saving_pct",
        "base_aux_Ns",
        "selected_aux_Ns",
        "base_work_kJ",
        "selected_work_kJ",
        "base_peak_kW",
        "selected_peak_kW",
        "base_wheel",
        "selected_wheel",
        "sweep_deg",
    ]:
        values = [r[k] for r in rows if r[k] is not None]
        if values:
            out[k] = dict(
                total=sum(values),
                median=float(np.median(values)),
                minimum=min(values),
                maximum=max(values),
                mean=float(np.mean(values)),
            )
    base = out["baseline_Ns"]["total"]
    counts = Counter(r["result"] for r in rows)
    return dict(
        n=len(rows),
        decision=dict(counts),
        zero=sum(r["selected_Ns"] == 0 for r in rows),
        base_no_propellant=sum(r["baseline_Ns"] == 0 for r in rows),
        work_increased=sum(r["selected_work_kJ"] > r["base_work_kJ"] + 1e-6 for r in rows),
        peak_increased=sum(r["selected_peak_kW"] > r["base_peak_kW"] + 1e-6 for r in rows),
        aux_increased=sum(r["selected_aux_Ns"] > r["base_aux_Ns"] + 1e-4 for r in rows),
        sum_saving_pct=100 * out["saved_Ns"]["total"] / base if base else None,
        **out,
    )


def summarize(rows, archive):
    diagnostics = {}
    for stage in (0, 1):
        for role in ROLES:
            trials = [
                runs[stage][role]
                for runs in archive.values()
                if len(runs) > stage and role in runs[stage]
            ]
            diagnostics[f"round{stage + 1}_{role}"] = dict(
                cases=len(trials),
                success=sum(bool(t["readings"]) for t in trials),
                calls=sum(len(t["attempts"]) for t in trials),
                discards=dict(
                    Counter(r["discard"] for t in trials for r in t["attempts"] if r.get("discard"))
                ),
            )

    def gather(study):
        part = [r for r in rows if r["capacity"] == study]
        return dict(
            all=series(part),
            vehicles={k: series([r for r in part if r["vehicle"] == k]) for k in ORDER},
            example={r["vehicle"]: r for r in part if r["axis"] == 8},
        )

    return dict(
        schema=SCHEMA,
        count=len(rows),
        trials=diagnostics,
        version1=economy_follow.FIRST,
        version2=economy.sources(),
        controller=file_digest(Path(economy_follow.__file__)),
        steps=[1200, 2400],
        valve_ticks=TICKS.tolist(),
        fractions=economy.STUDIES,
        **{name: gather(name) for name in economy.STUDIES},
    )


def documents(data=DATA):
    groups = {}
    for key in ORDER:
        f = data / f"{key}.json.gz"
        group = json.loads(gzip.decompress(f.read_bytes()))
        if any(v[0]["key"] != key for v in group.values()) or groups.keys() & group.keys():
            raise ValueError("Repeated or misplaced record")
        groups.update(group)
    if set(groups) != {label(*s) for s in designs()}:
        raise ValueError("Regime/vehicle/axis mismatch")
    return groups


def build(base=None):
    create = base is not None
    groups = {label(*slot): phases(base, slot) for slot in designs()} if create else documents()
    rows = []
    for slot in designs():
        runs = groups[label(*slot)]
        try:
            checked(slot, runs)
            rows.append(compare(slot, runs))
        except (ValueError, KeyError) as exc:
            raise ValueError(f"Bad trial {slot}: {exc}") from exc
    summary = summarize(rows, groups)
    if create:
        DATA.mkdir(parents=True, exist_ok=True)
        for key in ORDER:
            payload = {k: v for k, v in groups.items() if v[0]["key"] == key}
            (DATA / f"{key}.json.gz").write_bytes(gzip.compress(encode(payload), mtime=0))
        if documents() != groups:
            raise ValueError("Archive differs")
        with TABLE.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
    else:
        with TABLE.open(newline="") as f:
            for raw, expected in zip(csv.DictReader(f), rows, strict=True):
                if raw != {k: "" if v is None else str(v) for k, v in expected.items()}:
                    raise ValueError("Table mismatch")
    summary.update(
        tables={p.name: file_digest(p) for p in [TABLE] + [DATA / f"{k}.json.gz" for k in ORDER]}
    )
    if create:
        pack(SUMMARY, summary)
    elif read(SUMMARY) != summary:
        raise ValueError("Summary mismatch")
    return summary


def replay(slot, groups):
    runs = groups[label(*slot)]
    a = checked(slot, runs)
    for name, trial in selected(slot, runs):
        check_program(a, name == "locked", trial, replay=True)
        print(*slot, name, "matched", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_mutually_exclusive_group()
    sub.add_argument("--create", type=Path, help="Study root containing fuel1 and fuel2")
    sub.add_argument("--replay", nargs=3, metavar=("VEHICLE", "AXIS", "STUDY"))
    args = p.parse_args()
    if args.replay:
        key, i, study = args.replay
        replay((key, int(i), study), documents())
    else:
        report = build(args.create)
        for name in economy.STUDIES:
            r = report[name]["all"]
            print(name, r["decision"], r["sum_saving_pct"])
