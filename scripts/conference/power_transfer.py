"""Sensitivity to initialization. Reuse each rated-power limb trajectory at half power.

Exactly the same 52 tasks, block counts and limits as the half-power part of
supply.py. Neither method is allowed to peek at the other's current solution.
"""

import argparse
from functools import lru_cache
from pathlib import Path
from time import perf_counter

import numpy as np

from ambac.twin.control.coupled.command import Program
from ambac.twin.control.coupled.search import Search
from ambac.twin.control.coupled.seed import Seed
from ambac.twin.control.gate import digest, file_digest
from scripts.conference import direct_records as dr
from scripts.conference import power_shutoff as ps
from scripts.conference import renewed, selection, supply
from scripts.conference import valve_test as vt
from scripts.conference.media import OUT, pack, read

PATH = OUT / "data/power_transfer.json"
CSV = OUT / "power_transfer.csv"


def tasks():
    return [s for s in supply.design() if s[0] == "half"]


@lru_cache(maxsize=1)
def parents():
    pairs = supply.load()
    return {s: pairs["rated", *s[1:]]["limbs"] for s in tasks()}


@lru_cache(maxsize=1)
def versions():
    return dict(
        schema="ambac.power.transfer/1",
        source=file_digest(supply.PATH),
        code=file_digest(Path(__file__)),
        shutoff=file_digest(Path(vt.__file__)),
    )


def header(slot, kind):
    if slot not in parents() or kind not in supply.KINDS:
        raise ValueError("Unexpected task")
    source = parents()[slot]
    row = supply.header(slot, kind)
    if not source["passed"] or source["settings"] != dict(
        row["settings"], mode="limbs", power_kw=2 * row["settings"]["power_kw"]
    ):
        raise ValueError("Transfer requires a verified pure-limb plan at twice this cap")
    return dict(
        row,
        study="budget-transfer-" + kind,
        seed=dr.identifier(dr.code(source)),
        method=digest(versions()),
    )


def verify(slot, group, *, replay=False):
    if set(group) != {*supply.KINDS, "counter"}:
        raise ValueError("Incomplete continuation")
    for kind in supply.KINDS:
        row = group[kind]
        if (
            any(row[k] != value for k, value in header(slot, kind).items())
            or type(row["passed"]) is not bool
            or not 1 <= len(row["attempts"]) <= 9
            or row["passed"] == ("reason" in row["attempts"][-1])
            or row["passed"] != ("readings" in row)
            or row["passed"] != ("commands" in row)
            or (row["passed"] and kind == "dilate") != ("passive_ticks" in row)
        ):
            raise ValueError("Unpaired power transfer")
        if not row["passed"]:
            continue
        if kind == "dilate":
            src = parents()[slot]
            peak = max(x["peak_power_kW"] for x in src["readings"])
            ratio = max(1, peak / (0.995 * row["settings"]["power_kw"])) ** (1 / 3)
            ticks = int(np.ceil(sum(src["commands"]["ticks"]) * ratio))
            if row["commands"] != src["commands"] or row["passive_ticks"] != ticks:
                raise ValueError("Wrong power or shape during transfer")
        dr.program_checks(row, replay=replay, passive_ticks=row.get("passive_ticks"))
    on, off = group["both"], group["counter"]
    if on["passed"] != (off is not None):
        raise ValueError("Missing same-clock shutoff")
    if off is not None:
        ps.validate(on, off)
        if replay and vt.compare(on) != off:
            raise ValueError("Changed same-clock shutoff")
    return group


def run(slot):
    _, k, i = slot
    src = parents()[slot]
    seed = Seed.prepare(k, i, dr.case(k, i), "limbs", Program.read(src["commands"]))
    group = {}
    for kind in supply.KINDS:
        head = header(slot, kind)
        start = perf_counter()
        if kind == "dilate":
            trial, _ = renewed.dilation(k, "limbs", i, src, head["settings"]["power_kw"])
        else:
            trial, _ = Search(seed=seed, **head["settings"]).run(i)
        group[kind] = dict(head, **trial, host_s=perf_counter() - start)
    group["counter"] = vt.compare(group["both"]) if group["both"]["passed"] else None
    return verify(slot, group)


def load():
    a = read(PATH)
    if a["method"] != versions() or a["checksum"] != digest(a["groups"]):
        raise ValueError("Wrong power transfer version or checksum")
    return {s: verify(s, row) for s, row in zip(tasks(), a["groups"], strict=True)}


def table():
    selected = read(selection.PATH)
    selection.table(selected)
    result = []
    for slot, group in load().items():
        _, k, i = slot
        jets = selected["vehicles"][k][i]["choices"]["jets"]
        result.append(ps.metrics(slot, group, jets, group["counter"]))
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--action", choices=["run", "collect", "check", "replay"], default="run")
    p.add_argument("--shard", type=int, nargs=2, default=(0, 1))
    a = p.parse_args()
    rank, total = a.shard
    if not 0 <= rank < total or a.action == "collect" and total != 1:
        raise ValueError("Invalid partition")
    if a.action == "check":
        rows = table()
        print(len(rows), *(sum(bool(r[k + "_s"]) for r in rows) for k in supply.KINDS))
        return
    published = load() if a.action == "replay" else None
    collected = []
    for ix, slot in enumerate(tasks()):
        if ix * 17 % 52 % total != rank:
            continue
        if published is not None:
            group = verify(slot, published[slot], replay=True)
        else:
            path = a.folder / (supply.label(slot) + ".json")
            if a.action == "run" and not path.exists():
                row = run(slot)
                path.parent.mkdir(parents=True, exist_ok=True)
                part = path.with_suffix(".partial")
                pack(part, row)
                part.replace(path)
            group = verify(slot, read(path))
        collected.append(group)
        print(
            supply.label(slot),
            *(group[k].get("readings", [{}])[-1].get("time_s", "-") for k in supply.KINDS),
            flush=True,
        )
    if a.action == "collect":
        pack(PATH, dict(method=versions(), groups=collected, checksum=digest(collected)))
        ps.write_csv(table(), CSV)


if __name__ == "__main__":
    main()
