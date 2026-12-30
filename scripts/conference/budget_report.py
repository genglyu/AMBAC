"""Equal-clock retest with both measured mechanical work and peak power capped by the conventional maneuver."""

import argparse
import csv
from collections import Counter
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from scripts.conference import budget_sweep as sweep
from scripts.conference import fuel, fuel_floor, power_budget
from scripts.conference.learning.archive import store, unpack
from scripts.conference.media import OUT, pack, read

TABLE = OUT / "budget.csv"
SUMMARY = OUT / "data" / "budget.json"
FILES = OUT / "data" / "budget"
MODES = ("locked", "open", "gain", "smooth")
SCHEMA = "ambac.equal.budget/1"


def designs():
    for key in ORDER:
        for i in range(26):
            yield key, i, "rated"


def documents(base=None):
    out = {}
    for key in ORDER:
        expected = {
            sweep.name(key, i, extra) for i in range(26) for extra in (sweep.OPTIONS if i == 8 else (0,))
        }
        if base is not None:
            rows = {name: read(base / name) for name in sorted(expected)}
        else:
            rows = unpack(FILES / f"{key}.json.gz")
        if set(rows) != expected or out.keys() & rows.keys():
            raise ValueError("Budget sweep must contain each paired attempt once")
        out.update(rows)
    return out


def validate(slot, parents, extra_runs):
    key, i, name = slot
    source = parents[fuel.label(*slot)]
    a = fuel.checked(slot, source)
    pair = [t for _, t in fuel.selected(slot, source)]
    if name != "rated" or len(pair) != 2:
        raise ValueError("Expected one verified pair on the same wheels")
    candidates = dict(zip(MODES[:2], pair, strict=True))
    for role, extra in zip(MODES[2:], sweep.OPTIONS, strict=True):
        if i != 8 and extra:
            continue
        r = extra_runs[sweep.name(key, i, extra)]
        if not sweep.settings(key, i, extra, pair).items() <= r.items():
            raise ValueError("Different baseline, limits, or restricted solver")
        t = r["plan"]
        fuel.check_program(a, False, t)
        if t["readings"] and not power_budget.accepted(pair[0]["readings"][-1], t["readings"]):
            raise ValueError("Saved a rejected constraint")
        candidates[role] = t
    return a, candidates


def choice(candidates):
    baseline = candidates["locked"]
    bound = baseline["readings"][-1]["scalar_Ns"]
    if not bound > 0:
        raise ValueError("Need a nonzero baseline for paired saving")
    verified = {k: sweep.allowed(v, baseline) for k, v in candidates.items()}

    def order(k):
        fine = candidates[k]["readings"][-1]
        return fine["scalar_Ns"], fine["work_kJ"], fine["peak_power_kW"], MODES.index(k)

    winner = min((k for k in candidates if verified[k]), key=order)
    threshold = max(0.01, bound * 1e-6)
    if order(winner)[0] >= bound - threshold:
        winner = "locked"
    return winner, verified


def compare(slot, candidates, analytic):
    name, i, _ = slot
    if analytic["trial"] != fuel.label(*slot):
        raise ValueError("Different analytical bound")
    winner, valid = choice(candidates)
    base, open_case, after = [candidates[k]["readings"][-1] for k in ("locked", "open", winner)]
    before, new = base["scalar_Ns"], after["scalar_Ns"]
    if (
        not np.isclose(analytic["locked_Ns"], before)
        or not np.isclose(analytic["active_Ns"], open_case["scalar_Ns"])
        or base["time_s"] != after["time_s"]
        or not valid[winner]
        or new > before
    ):
        raise ValueError("Mismatched selected control")
    row = dict(
        trial=analytic["trial"],
        vehicle=name,
        axis=i,
        result=winner,
        seconds=after["time_s"],
        baseline_Ns=before,
        selected_Ns=new,
        saved_Ns=before - new,
        saving_pct=100 * ((before - new) / before),
        base_aux_Ns=base["rcs_Ns"],
        selected_aux_Ns=after["rcs_Ns"],
        base_work_kJ=base["work_kJ"],
        selected_work_kJ=after["work_kJ"],
        base_peak_kW=base["peak_power_kW"],
        selected_peak_kW=after["peak_power_kW"],
        base_wheel=base["wheel_use"],
        selected_wheel=after["wheel_use"],
        sweep_deg=after["sweep_deg"],
        work_ratio=after["work_kJ"] / base["work_kJ"],
        peak_ratio=after["peak_power_kW"] / base["peak_power_kW"],
        floor_Ns=analytic["floor_Ns"],
        below_bound=new + fuel_floor.MARGIN_NS < analytic["floor_Ns"],
    )
    for k in MODES[1:-1]:
        r = candidates[k]
        values = r["readings"]
        row[k + "_status"] = (
            "pass" if valid[k] else "unmatched_budget" if values else r["attempts"][-1]["discard"]
        )
        row[k + "_Ns"] = values[-1]["scalar_Ns"] if values else None
    return row


def series(rows):
    metrics = fuel.series(rows)
    for field in ("work_ratio", "peak_ratio"):
        values = [r[field] for r in rows]
        metrics[field] = dict(median=float(np.median(values)), maximum=max(values))
    return metrics | dict(
        accepted={k: sum(r[k + "_status"] == "pass" for r in rows) for k in MODES[1:-1]},
        improved=sum(r["result"] != "locked" for r in rows),
        below_bound=sum(r["below_bound"] for r in rows),
        below_with_firing=sum(r["below_bound"] and r["selected_Ns"] > 0 for r in rows),
        combined_fired=sum(r["result"] != "locked" and r["selected_Ns"] > 0 for r in rows),
        recovered=sum(r["result"] != "locked" and r["open_status"] != "pass" for r in rows),
        still_tighter=sum(r["selected_Ns"] < r["open_Ns"] - 0.01 for r in rows),
    )


def process(folder=None):
    records, base = documents(folder), fuel.documents()
    bounds = {r["trial"]: r for r in read(fuel_floor.OUTPUT)["rows"]}
    rows = []
    example = {}
    for slot in designs():
        _, controls = validate(slot, base, records)
        bound = bounds[fuel.label(*slot)]
        # Give each of the 130 directions exactly the same search family.
        # The separately designated axis 08 also has a secondary, smoother search.
        if slot[1] == 8:
            example[slot[0]] = compare(slot, controls, bound)
        rows.append(compare(slot, {k: v for k, v in controls.items() if k != "smooth"}, bound))
    if folder is not None:
        for key in ORDER:
            part = {k: v for k, v in records.items() if v["vehicle"] == key}
            store(FILES / f"{key}.json.gz", part)
        if records != documents():
            raise ValueError("Changed archive")
        with TABLE.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
    else:
        with TABLE.open(newline="") as f:
            for raw, expected in zip(csv.DictReader(f), rows, strict=True):
                if raw != {k: "" if v is None else str(v) for k, v in expected.items()}:
                    raise ValueError("Budget table changed")
    doc = dict(
        schema=SCHEMA,
        runs=len(records),
        calls=sum(len(v["plan"]["attempts"]) for v in records.values()),
        rejected_steps=dict(
            Counter(
                a["discard"] for v in records.values() for a in v["plan"]["attempts"] if a.get("discard")
            )
        ),
        terminal={k: dict(Counter(r[k + "_status"] for r in rows)) for k in MODES[1:-1]},
        all=series(rows),
        vehicles={k: series([r for r in rows if r["vehicle"] == k]) for k in ORDER},
        example=example,
        designs=dict(primary="all 130, extra=0", extended="five axis 08 cases only, extra=0 or 3"),
        sources={
            p.name: file_digest(p)
            for p in [
                Path(sweep.__file__),
                Path(power_budget.__file__),
                Path(__file__),
                TABLE,
                fuel.SUMMARY,
                fuel_floor.OUTPUT,
                *[FILES / f"{k}.json.gz" for k in ORDER],
            ]
        },
    )
    if folder is not None:
        pack(SUMMARY, doc)
    elif read(SUMMARY) != doc:
        raise ValueError("Inconsistent measurements or selections")
    return doc


def replay(slot):
    a, controls = validate(slot, fuel.documents(), documents())
    winner, _ = choice(controls)
    common, _ = choice({k: v for k, v in controls.items() if k != "smooth"})
    for m in dict.fromkeys(("locked", common, winner)):
        fuel.check_program(a, m == "locked", controls[m], replay=True)
        print(*slot, m, "matched", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_mutually_exclusive_group()
    sub.add_argument("--create", type=Path)
    sub.add_argument("--replay", nargs=2, metavar=("VEHICLE", "AXIS"))
    a = p.parse_args()
    if a.replay:
        name, i = a.replay
        replay((name, int(i), "rated"))
    else:
        r = process(a.create)
        print(r["all"]["decision"], r["all"]["sum_saving_pct"], r["all"]["below_bound"])
