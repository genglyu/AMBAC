"""Peak-power comparison on the complete set of biped directions. Both searches start with closed valves.

Keep this sensitivity experiment separate from the unrestricted clock table.
Each task has two power settings, a dilated reference and two planning attempts.
"""

import argparse
from functools import lru_cache
from pathlib import Path
from time import perf_counter

import numpy as np

from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.coupled.command import Program
from ambac.twin.control.coupled.search import Search
from ambac.twin.control.coupled.seed import Seed
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.design_data import DATA, ORDER
from scripts.conference import direct_records as dr
from scripts.conference import renewed
from scripts.conference.media import OUT, pack, read

LEVELS = {"rated": 1.0, "half": 0.5}
KINDS = ("dilate", "limbs", "both")
PATH = OUT / "data/supply.json"


def design():
    for i in range(26):
        for k in ORDER[:2]:
            for level in LEVELS:
                yield level, k, i


def label(slot):
    level, k, i = slot
    return f"{level}/{k}-{i:02}"


@lru_cache(maxsize=1)
def sources():
    proposals = {dr.code(r): r for r in renewed.load()}
    for _, k, i in design():
        s = proposals["revised", k, i, "limbs"]
        if not s["passed"] or not s["settings"]["local"] or s["settings"]["power_kw"] is not None:
            raise ValueError("Missing unpowered source")
    return proposals


@lru_cache(maxsize=1)
def inputs():
    return dict(
        schema="ambac.biped.power/1",
        parent=renewed.inputs(),
        seed=file_digest(renewed.PATH),
        version=file_digest(Path(__file__)),
    )


def source(slot):
    _, key, i = slot
    return sources()["revised", key, i, "limbs"]


def header(slot, kind):
    level, k, i = slot
    s = source(slot)
    mode = "limbs" if kind == "dilate" else kind
    return dict(
        study="budget-" + level + "-" + kind,
        axis=i,
        settings=dict(s["settings"], mode=mode, power_kw=DATA[k]["generator_kW"] * LEVELS[level]),
        method=digest(inputs()),
        rotvec_deg=(DIRECTIONS[i] * 30).tolist(),
        seed=dr.identifier(dr.code(s)),
    )


def verify(slot, pair, *, replay=False):
    if set(pair) != set(KINDS):
        raise ValueError("Incomplete power experiment")
    for kind, t in pair.items():
        head = header(slot, kind)
        if (
            any(t[key] != v for key, v in head.items())
            or type(t["passed"]) is not bool
            or not 1 <= len(t["attempts"]) <= 9
            or t["passed"] == ("reason" in t["attempts"][-1])
            or t["passed"] != ("readings" in t)
            or t["passed"] != ("commands" in t)
            or (kind == "dilate" and t["passed"]) != ("passive_ticks" in t)
        ):
            raise ValueError("Inconsistent power contrast")
        if t["passed"]:
            if kind == "dilate":
                s = source(slot)
                peak = max(x["peak_power_kW"] for x in s["readings"])
                ticks = int(
                    np.ceil(
                        sum(s["commands"]["ticks"])
                        * max(1, peak / (0.995 * t["settings"]["power_kw"])) ** (1 / 3)
                    )
                )
                if t["commands"] != s["commands"] or t["passive_ticks"] != ticks:
                    raise ValueError("Different path or dilation")
            dr.program_checks(t, replay=replay, passive_ticks=t.get("passive_ticks"))
    return pair


def run(slot):
    _, k, i = slot
    pair = {}
    src = source(slot)
    p = Program.read(src["commands"])
    seed = Seed.prepare(k, i, dr.case(k, i), "limbs", p)
    for kind in KINDS:
        tic = perf_counter()
        item = header(slot, kind)
        if kind == "dilate":
            record, _ = renewed.dilation(k, "limbs", i, src, item["settings"]["power_kw"])
        else:
            record, _ = Search(seed=seed, **item["settings"]).run(i)
        pair[kind] = dict(item, **record, host_s=perf_counter() - tic)
    return verify(slot, pair)


def load():
    archive = read(PATH)
    if archive["method"] != inputs() or archive["checksum"] != digest(archive["groups"]):
        raise ValueError("Changed power trial archive")
    return {s: verify(s, pair) for s, pair in zip(design(), archive["groups"], strict=True)}


def jobs(folder, shard, action):
    rank, total = shard
    if not 0 <= rank < total or action == "collect" and total != 1:
        raise ValueError("Invalid workload")
    groups = []
    for idx, slot in enumerate(design()):
        # Permute the two vehicles and both power settings across ranks.
        if (idx * 37 % 104) % total != rank:
            continue
        path = folder / (label(slot) + ".json")
        if action == "run" and not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            pair = run(slot)
            tmp = path.with_suffix(".partial")
            pack(tmp, pair)
            tmp.replace(path)
        pair = verify(slot, read(path), replay=action == "replay")
        groups.append(pair)
        print(
            label(slot),
            *(
                t["readings"][1]["time_s"] if t["passed"] else t["attempts"][-1]["reason"]
                for t in pair.values()
            ),
            flush=True,
        )
    if action == "collect":
        pack(PATH, dict(method=inputs(), groups=groups, checksum=digest(groups)))
        load()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--shard", type=int, nargs=2, default=(0, 1))
    p.add_argument("--action", choices=("run", "collect", "replay", "check"), default="run")
    a = p.parse_args()
    if a.action == "check":
        data = load()
        print(len(data), *(sum(x[k]["passed"] for x in data.values()) for k in KINDS))
    else:
        jobs(a.folder, a.shard, a.action)
