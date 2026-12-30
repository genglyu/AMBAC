"""Re-test the capped biped commands with the valves disabled.

The two searches share a seed. Their completion times alone cannot distinguish
a different path from an effect of firing. Keep failures and same-clock tests
separate from the main table without a positive-power limit.
"""

import argparse
import csv
from pathlib import Path

from ambac.twin.control.gate import digest, file_digest
from scripts.conference import selection, supply
from scripts.conference import valve_test as vt
from scripts.conference.atlas_data import HZ, valid_ticks
from scripts.conference.media import OUT, pack, read

PATH = OUT / "data/power_shutoff.json"
CSV = OUT / "supply.csv"


def validate(row, counter):
    vt.check(row, counter)
    for m in row["readings"]:
        if m["sweep_deg"] <= 1e-6 or m["scalar_Ns"] <= 0:
            raise ValueError("Expected both moving joints and nonzero impulse")
    if counter["power_kw"] is None or not counter["group"].startswith("budget-"):
        raise ValueError("Unexpected unconstrained source")
    for m, v in zip(row["readings"], counter["off"], strict=True):
        if "failure" in v:
            if "ideal_tracking" not in counter or "off_verified" in counter:
                raise ValueError("Missing ideal diagnostic")
            continue
        # flight.total_s ends at cutoff. disabled() checks drift_s separately.
        if (
            abs(v["total_s"] - m["time_s"]) > 1e-8
            or v["step_s"] != m["step_s"]
            or v["error_deg"] < 0
            or v["peak_power_kW"] < 0
        ):
            raise ValueError("Counterfactual timing or sign mismatch")
    if "off_verified" in counter and any(v["error_deg"] > 0.001 for v in counter["off"]):
        raise ValueError("Failed shutoff with claimed success")


def active(pairs):
    for slot, pair in pairs.items():
        if pair["both"]["passed"]:
            yield slot, pair["both"]


def load():
    archive = read(PATH)
    if archive["source"] != file_digest(supply.PATH) or archive["checksum"] != digest(archive["trials"]):
        raise ValueError("Unmatched shutoff results")
    pairs = supply.load()
    counters = {}
    for (slot, row), counter in zip(active(pairs), archive["trials"], strict=True):
        validate(row, counter)
        counters[slot] = counter
    return pairs, counters


def ticks(reading):
    t = reading["time_s"]
    count = valid_ticks(round(t * HZ))
    if t != count / HZ:
        raise ValueError("Unexpected fractional command count")
    return count


def metrics(slot, pair, jets, counter):
    level, key, axis = slot
    cap = pair["both"]["settings"]["power_kw"]
    if jets["mode"] != "jets" or jets["peak_kW"] > cap or not jets["kg"] > 0:
        raise ValueError("Wrong locked-jet reference")
    r = dict(
        vehicle=key,
        axis=axis,
        budget=level,
        cap_kW=cap,
        seed=pair["limbs"]["seed"],
        jets_s=valid_ticks(jets["ticks"]) / HZ,
        jets_source=jets["source"],
    )
    for kind in supply.KINDS:
        row = pair[kind]
        m = row["readings"][1] if row["passed"] else None
        r[kind + "_s"] = ticks(m) / HZ if m else None
        for field in ("peak_power_kW", "work_kJ", "scalar_Ns", "error_deg"):
            r[kind + "_" + field] = m[field] if m else None
        r[kind + "_failure"] = None if m else row["attempts"][-1]["reason"]
    if (counter is not None) != pair["both"]["passed"]:
        raise ValueError("Mismatched counterfactual")
    r.update(
        shutoff_ok=None,
        shutoff_error_deg=None,
        shutoff_failure=None,
        repair_ok=None,
        repair_change_deg=None,
        repair_failure=None,
    )
    if counter is not None:
        r.update(
            shutoff_ok=int("off_verified" in counter),
            shutoff_error_deg=counter["off"][1].get("error_deg"),
            shutoff_failure=counter.get("off_failed"),
            repair_ok=int("repair" in counter),
            repair_change_deg=counter.get("repair", {}).get("max_change_deg"),
            repair_failure=counter.get("reason"),
        )
    return r


def table():
    pairs, counters = load()
    selected = read(selection.PATH)
    selection.table(selected)
    rows = []
    for slot, pair in pairs.items():
        _, key, axis = slot
        jets = selected["vehicles"][key][axis]["choices"]["jets"]
        rows.append(metrics(slot, pair, jets, counters.get(slot)))
    return rows


def write_csv(rows, path=CSV):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--shard", type=int, nargs=2, default=(0, 1))
    p.add_argument("--collect", action="store_true")
    p.add_argument("--replay", action="store_true")
    p.add_argument("--working", type=Path)
    a = p.parse_args()
    index, total = a.shard
    if not 0 <= index < total or (a.collect and (total != 1 or a.working or a.replay)):
        raise ValueError("Invalid collection")
    if a.working:
        pairs = {}
        for slot in supply.design():
            file = a.working / (supply.label(slot) + ".json")
            if file.is_file():
                pairs[slot] = supply.verify(slot, read(file))
    else:
        pairs = supply.load()
    rows = []
    for slot, pair in list(pairs.items())[index::total]:
        if not pair["both"]["passed"]:
            continue
        row = pair["both"]
        slot_name = supply.label(slot)
        path = a.folder / (slot_name + ".json")
        if not path.exists() and not (a.replay or a.collect):
            counter = vt.compare(row)
            validate(row, counter)
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp = path.with_suffix(".partial")
            pack(tmp, counter)
            tmp.replace(path)
        item = read(path)
        validate(row, item)
        if a.replay and item != vt.compare(row):
            raise ValueError(f"Changed shutoff result for {slot_name}")
        rows.append(item)
        print(slot_name, "off_verified" in item, "repair" in item, flush=True)
    if a.collect:
        pack(PATH, dict(source=file_digest(supply.PATH), trials=rows, checksum=digest(rows)))
        write_csv(table())
        print(
            "paired",
            len(rows),
            "shut",
            sum("off_verified" in x for x in rows),
            "repaired",
            sum("repair" in x for x in rows),
        )


if __name__ == "__main__":
    main()
