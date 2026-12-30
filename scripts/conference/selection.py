"""Build a simulator-witnessed menu. An optional actuator group can remain idle."""

import csv
from pathlib import Path

import numpy as np

from ambac.twin.common import G0
from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from scripts.conference import direct_records as dr
from scripts.conference import pathcheck, renewed, repath, valve_test
from scripts.conference.atlas_data import HZ, valid_ticks
from scripts.conference.media import OUT, pack, read

DATA = OUT / "data"
PATH = DATA / "selection.json"
COLUMNS = ("limbs", "jets", "both", "allow")
NORMAL = ("primary", "revised", "extra", "wide", "unlock")


def baseline(key, axis, atlas, extra):
    label = f"{key}-{axis:02}"
    _, _, ticks, _, raw = pathcheck.tasks()[label]
    original = atlas["vehicles"][key][axis]["limbs"]["quick"]
    if ticks != original["ticks"] or not raw["passed"]:
        raise ValueError("Unmatched limb source")
    for name, t, m in [("spline", ticks, raw["refined"])] + [
        ("repath", r["ticks"], r["readings"][1]) for r in extra if r["passed"] and r["key"] == label
    ]:
        if name == "repath" and m["distance_m"] > 1.0e-4:
            raise ValueError("Replanned COM excursion")
        yield dict(
            source=f"{name}/{label}",
            mode="limbs",
            ticks=valid_ticks(t),
            kg=0.0,
            impulse_Ns=0.0,
            work_kJ=m["work_kJ"],
            peak_kW=m["peak_power_kW"],
            load=m["peak_torque"],
            margin=m["path_margin"],
            error_deg=m["target_error_deg"],
            spin_deg_s=m["hold_rate_deg_s"],
        )


def direct(r):
    if not r["passed"] or r["settings"]["power_kw"] is not None or r["settings"]["relaxed"]:
        raise ValueError("Not a standard qualified motion")
    m = r["readings"][1]
    mode = r["settings"]["mode"]
    if mode == "both":
        if not m["scalar_Ns"]:
            mode = "limbs"
        elif m["sweep_deg"] <= 1e-6:
            mode = "jets"
    ticks = valid_ticks(round(m["time_s"] * HZ))
    if ticks / HZ != m["time_s"]:
        raise ValueError("Invalid flight duration")
    return dict(
        source=dr.identifier(dr.code(r)),
        mode=mode,
        ticks=ticks,
        kg=m["kg_2000"],
        impulse_Ns=m["scalar_Ns"],
        work_kJ=m["work_kJ"],
        peak_kW=m["peak_power_kW"],
        load=m["torque_frac"],
        margin=m["reserve"],
        error_deg=m["error_deg"],
        spin_deg_s=m["hold_rate_deg_s"],
    )


def ranking(r):
    return valid_ticks(r["ticks"]), r["kg"], r["work_kJ"], r["source"]


def choose(candidates):
    """Choose only among actually integrated controls; no interpolation or synthetic times."""
    candidates = tuple(candidates)
    ids = set()
    for c in candidates:
        valid_ticks(c["ticks"])
        if (
            not isinstance(c["source"], str)
            or not c["source"].strip()
            or c["source"] in ids
            or c["mode"] not in COLUMNS[:3]
            or not 0 <= c["kg"] < np.inf
            or not 0 <= c["impulse_Ns"] < np.inf
            or not np.isclose(c["kg"] * G0 * 2000, c["impulse_Ns"], rtol=1e-7, atol=1e-7)
            or (c["kg"] == 0) != (c["mode"] == "limbs")
            or (c["impulse_Ns"] == 0) != (c["mode"] == "limbs")
            or not 0 <= c["work_kJ"] < np.inf
            or not 0 <= c["peak_kW"] < np.inf
            or not 0 <= c["load"] <= 1.000001
            or not 0.01 - 1e-6 <= c["margin"] <= 0.5
            or not all(0 <= c[k] <= 0.001 for k in ("error_deg", "spin_deg_s"))
        ):
            raise ValueError("Invalid or duplicate candidate")
        ids.add(c["source"])
    result = {}
    for k in COLUMNS:
        subset = [v for v in candidates if v["mode"] == k or k == "allow"]
        result[k] = min(subset, key=ranking, default=None)
    if not result["limbs"] or not result["jets"]:
        raise ValueError("Incomplete physical task")
    if any(result["allow"]["ticks"] > result[m]["ticks"] for m in ("limbs", "jets")):
        raise ArithmeticError("The menu lost an admissible control")
    return result


def task(key, i, atlas, extra, trials, ablations):
    name = f"{key}-{i:02}"
    rows = list(baseline(key, i, atlas, extra))
    tags = []
    for r in trials:
        group, k, index, m = dr.code(r)
        if group not in NORMAL or k != key or i != index or not r["passed"]:
            continue
        rows.append(direct(r))
        if valve_test.eligible(r):
            off = ablations[dr.code(r)]
            if "off_verified" in off:
                rows.append(direct(valve_test.counterpart(r, off, repair=False)))
            if "repair" in off:
                rows.append(direct(valve_test.counterpart(r, off, repair=True)))
        if m == "both":
            tags.append(group)
    choices = choose(rows)
    # Report the direct outcome independently of the retained single-family solutions.
    pure_best = min(choices["limbs"]["ticks"], choices["jets"]["ticks"])
    lead = pure_best - choices["allow"]["ticks"]
    old = atlas["vehicles"][key][i]
    if any(
        choices["allow"]["ticks"] > old[m]["quick"]["ticks"]
        for m in ("limbs", "hybrid", "jets")
        if old[m]["quick"]
    ):
        raise ValueError("A historical witness warrants an additional path check")
    return dict(
        code=name, axis=i, choices=choices, count=len(rows), combined_groups=tags, gain_ticks=lead
    )


def records():
    trials = dr.load() + renewed.load()
    return trials, {(r["group"], r["vehicle"], r["axis"], "both"): r for r in valve_test.load(trials)}


def collect():
    trials, ablations = records()
    atlas = read(DATA / "atlas.json")
    pathcheck.load()
    extra = repath.load()
    sources = {
        p.stem: file_digest(p)
        for p in (
            DATA / "atlas.json",
            dr.PATH,
            renewed.PATH,
            repath.PATH,
            pathcheck.PATH,
            valve_test.PATH,
        )
    }
    sources["comparison"] = file_digest(Path(__file__))
    fleet = {k: [task(k, i, atlas, extra, trials, ablations) for i in range(26)] for k in ORDER}
    return dict(
        schema="ambac.selection/1",
        hz=HZ,
        angle_deg=30,
        isp_s=2000,
        coast_s=2,
        axes=atlas["axes"],
        sources=sources,
        vehicles=fleet,
    )


def write_csv(data, path):
    fields = [
        "vehicle",
        "axis",
        "x",
        "y",
        "z",
        "permission",
        "verified",
        "used",
        "duration_s",
        "ticks",
        "source",
        "kg",
        "impulse_Ns",
        "work_kJ",
        "peak_kW",
        "load",
        "margin",
        "error_deg",
        "spin_deg_s",
        "reason",
    ]
    with path.open("w", encoding="utf-8-sig", newline="") as out:
        writer = csv.DictWriter(out, fields, lineterminator="\n")
        writer.writeheader()
        for key, series in data["vehicles"].items():
            for r in series:
                i = r["axis"]
                x, y, z = data["axes"][i]
                for group in COLUMNS:
                    m = r["choices"][group]
                    row = dict(
                        vehicle=key, axis=i, x=x, y=y, z=z, permission=group, verified=int(m is not None)
                    )
                    if m is not None:
                        row.update(m)
                        row["used"] = row.pop("mode")
                        row["duration_s"] = valid_ticks(row["ticks"]) / HZ
                    else:
                        row.update(reason="no_verified_joint_firing_program")
                    writer.writerow(row)


def table(data):
    """Convert explicit blanks for simultaneous use to infinity for deadline counts only."""
    if data["hz"] != HZ or len(data["axes"]) != 26 or set(data["vehicles"]) != set(ORDER):
        raise ValueError("Unmatched population or clock")
    out = np.full((len(ORDER), 26, len(COLUMNS)), np.inf)
    for v, key in enumerate(ORDER):
        for i, r in zip(range(26), data["vehicles"][key], strict=True):
            c = r["choices"]
            if (
                r["axis"] != i
                or r["code"] != f"{key}-{i:02}"
                or any(c[k] is not None and c[k]["mode"] != k for k in COLUMNS[:3])
                or c != choose(c[k] for k in COLUMNS[:3] if c[k] is not None)
                or r["gain_ticks"] != min(c["limbs"]["ticks"], c["jets"]["ticks"]) - c["allow"]["ticks"]
            ):
                raise ValueError("Inconsistent timing or strategy selection")
            for j, group in enumerate(COLUMNS):
                if c[group] is not None:
                    out[v, i, j] = valid_ticks(c[group]["ticks"])
    return out


if __name__ == "__main__":
    report = collect()
    t = table(report)
    pack(PATH, report)
    write_csv(report, OUT / "selection.csv")
    print("Shape, jets, both used, optional")
    print(t[:, 8] / HZ)
    print("Strict", np.sum(t[:, :, 3] < t[:, :, :2].min(2), axis=1))
    print("4s", np.sum(t <= 4 * HZ, axis=(0, 1)), "18s", np.sum(t <= 18 * HZ, axis=(0, 1)))
