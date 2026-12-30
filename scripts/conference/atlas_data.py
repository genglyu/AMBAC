"""An offline index of the 130 reorientation tasks. Use only verified discrete clocks."""

import csv
import math
from collections import Counter
from pathlib import Path

import numpy as np

from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.design_data import ORDER
from scripts.conference.media import OUT, pack, read

MODES = ("limbs", "hybrid", "jets")
SCHEMA = "ambac.atlas/1"
HZ = 25
COMMON = 18 * HZ


def valid_ticks(value):
    """A 30 degree slew cannot be an empty interval, including in derived tables."""
    if type(value) is not int or value < 1:
        raise ValueError("Expected a strictly positive integer controller clock")
    return value


def check_pair(pair, ticks, *, limb):
    valid_ticks(ticks)
    a, b = pair
    if not math.isclose(a["step_s"], 1 / 1200) or not math.isclose(b["step_s"], 1 / 2400):
        raise ValueError("Expected original step and half step")
    for q in pair:
        if limb:
            angles = [q["target_error_deg"], q["joint_drift_deg"], q["hold_rate_deg_s"]]
            coast = q["coast_s"]
            conservation = [q["max_P_error_Ns"], q["max_H_error_Nms"]]
            ratios = [q["peak_rate"], q["peak_torque"]]
            margins = q["path_margin"]
            drift = [q["hold_error_m"], q["velocity_error_m_s"]]
        else:
            angles = [q["error_deg"], q["drift_deg"], q["spin_deg_s"]]
            coast = q["hold_s"]
            conservation = [q["P_error_Ns"], q["H_error_Nms"]]
            ratios = [q["load"]]
            margins = q["margin"]
            drift = [q["hold_m"], q["hold_speed"]]
            if not math.isclose(q["time_s"] * HZ, ticks) or not math.isclose(
                q["kg_2000"], q["scalar_Ns"] / (9.80665 * 2000)
            ):
                raise ValueError("Inconsistent time or specific impulse")
        if (
            not math.isclose(coast, 2)
            or not all(0 <= x <= 0.001 for x in angles)
            or not 0 <= drift[0] <= 1e-4
            or not 0 <= drift[1] <= 1e-5
            or not all(0 <= v <= 0.002 for v in conservation)
            or not margins >= 0.01 - 1e-6
            or not all(0 <= f <= 1 + 1.0e-6 for f in ratios)
            or not 0 <= q["work_kJ"] < math.inf
            or not limb
            and not 0 <= q["kg_2000"] < math.inf
        ):
            raise ValueError("Invalid recorded endpoint")
    return dict(
        ticks=ticks,
        kg=0 if limb else b["kg_2000"],
        work_kJ=b["work_kJ"],
        load=b["peak_torque" if limb else "load"],
        margin=margins,
        error_deg=angles[0],
        spin_deg_s=angles[-1],
    )


def collect(folder=OUT / "data"):
    sources = ("sphere", "practice", "expanded", "jet_sphere", "envelope")
    paths = {k: folder / f"{k}.json" for k in sources}
    entries = {k: read(v) for k, v in paths.items()}
    hashes = {k: file_digest(v) for k, v in paths.items()}
    groups = entries["envelope"]
    if any(groups[k] != hashes[k] for k in sources[:-1]) or groups["matched_s"] != 18:
        raise ValueError("Unpaired data sources")
    all_rows = sum([entries[k]["results"] for k in sources[:3]], [])
    ids = entries["expanded"]["stages"][-1]["witness"]
    jets = {(r["vehicle"], r["axis"]): r for r in entries["jet_sphere"]["results"]}
    rows = groups["results"]
    modes = {(r["vehicle"], r["axis"], r["mode"]): r for r in rows}
    count = len(ORDER) * len(DIRECTIONS)
    if len(ids) != count or len(jets) != count or len(rows) != len(modes) or len(rows) != count * 3:
        raise ValueError("Missing or duplicated task")
    by_body = {}
    for vehicle in ORDER:
        tasks = []
        for i, axis in enumerate(DIRECTIONS):
            code = f"{vehicle}-{i:02}"
            index = ids[code]
            path = all_rows[index]
            pair = modes[vehicle, i, "limbs"]
            ticks = round(path["time_s"] * HZ)
            if (
                not path["passed"]
                or path["vehicle"] != vehicle
                or path["axis"] != i
                or path["controls"] != pair["controls"]
                or not math.isclose(path["time_s"] * HZ, ticks)
                or not math.isclose(pair["original_s"] * HZ, ticks)
                or path["on_time"] != (ticks <= COMMON)
                or ("matched" in pair) != (ticks <= COMMON)
            ):
                raise ValueError("Mismatched limb witness")
            row = dict(axis=i, code=code, witness=index)
            short = check_pair((path["nominal"], path["refined"]), ticks, limb=True)
            fixed = check_pair(pair["matched"], COMMON, limb=True) if "matched" in pair else None
            row["limbs"] = dict(quick=short, fixed=fixed)
            for key in MODES:
                view = modes[vehicle, i, key]
                if view["direction"] != axis.tolist() or not np.allclose(
                    path["direction"], axis, rtol=0, atol=1e-12
                ):
                    raise ValueError("Mismatched direction")
                if key == "limbs":
                    continue
                if "reason" in view:
                    if key != "hybrid" or "quick" in view or "matched" in view:
                        raise ValueError("Inconsistent rejection")
                    row[key] = dict(quick=None, fixed=None, reason=view["reason"])
                    continue
                if key == "jets":
                    ref = jets[vehicle, i]
                    equal = ref["readings"]
                    if not ref["passed"] or digest(equal) != view["jet_reference"]:
                        raise ValueError("Unmatched jets")
                else:
                    equal = view["matched"]
                for q in equal + view["quick"]:
                    if q["vehicle"] != vehicle or q["gain"] != view["gain"]:
                        raise ValueError("Different calibration")
                fast = check_pair(view["quick"], view["bracket_ticks"][1], limb=False)
                row[key] = dict(quick=fast, fixed=check_pair(equal, COMMON, limb=False))
            tasks.append(row)
        by_body[vehicle] = tasks
    return dict(
        schema=SCHEMA,
        hz=HZ,
        angle_deg=30,
        coast_s=2,
        isp_s=2000,
        sources=hashes,
        gains=groups["gains"],
        axes=np.sign(DIRECTIONS).astype(int).tolist(),
        vehicles=by_body,
    )


def durations(atlas):
    """Rows are matched by physical task, absent trials stay outside every finite deadline."""
    return np.asarray(
        [
            [
                [
                    valid_ticks(r[m]["quick"]["ticks"]) if r[m]["quick"] is not None else np.inf
                    for m in MODES
                ]
                for r in atlas["vehicles"][k]
            ]
            for k in ORDER
        ]
    )


def to_csv(atlas, p: Path):
    fields = [
        "vehicle",
        "axis",
        "x",
        "y",
        "z",
        "mode",
        "clock",
        "verified",
        "duration_s",
        "kg",
        "work_kJ",
        "load",
        "margin",
        "error_deg",
        "spin_deg_s",
        "reason",
    ]
    with p.open("w", encoding="utf-8-sig", newline="") as out:
        w = csv.DictWriter(out, fields, lineterminator="\n")
        w.writeheader()
        for vehicle, series in atlas["vehicles"].items():
            for r in series:
                x, y, z = atlas["axes"][r["axis"]]
                for m in MODES:
                    for clock in ("quick", "fixed"):
                        q = r[m][clock]
                        record = dict(
                            vehicle=vehicle,
                            axis=r["axis"],
                            x=x,
                            y=y,
                            z=z,
                            mode=m,
                            clock=clock,
                            verified=int(q is not None),
                        )
                        if q is None:
                            record["reason"] = r[m].get("reason", "original_exceeds_deadline")
                        else:
                            record.update(q)
                            record["duration_s"] = valid_ticks(record.pop("ticks")) / HZ
                        w.writerow(record)


if __name__ == "__main__":
    atlas = collect()
    pack(OUT / "data/atlas.json", atlas)
    to_csv(atlas, OUT / "atlas.csv")
    print(
        Counter(
            m for series in atlas["vehicles"].values() for r in series for m in MODES if r[m]["quick"]
        )
    )
