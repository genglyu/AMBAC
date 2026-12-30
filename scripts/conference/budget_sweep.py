"""Extend the axis-08 paired work and power ceiling to all directions with rated rotors."""

import argparse
import time
from pathlib import Path

from ambac.twin.control.gate import digest, file_digest
from ambac.twin.design_data import ORDER
from scripts.conference import fuel, power_budget
from scripts.conference.media import pack, read

OPTIONS = (0, 3)
MARGIN = 0.91


def settings(key, i, extra, pair):
    return dict(
        vehicle=key,
        axis=i,
        study="rated",
        parents=digest(pair),
        extra=extra,
        margin=MARGIN,
        source=file_digest(Path(power_budget.__file__)),
    )


def name(key, i, extra):
    return f"{key}-{i:02}-{extra}.json"


def allowed(r, ref):
    if not r["readings"]:
        return False
    return all(
        a[k] <= b[k] + 1e-7
        for k in ("peak_power_kW", "work_kJ")
        for a, b in zip(r["readings"], ref["readings"], strict=True)
    )


def solve(key, i, extra, folder, out):
    slot = key, i, "rated"
    runs = fuel.phases(folder, slot) if folder else fuel.documents()[fuel.label(*slot)]
    a = fuel.checked(slot, runs)
    pair = [r for _, r in fuel.selected(slot, runs)]
    if len(pair) != 2:
        print(key, i, "no verified improving path")
        return
    info = settings(key, i, extra, pair)
    path = out / name(key, i, extra)
    if path.exists():
        previous = read(path)
        if not info.items() <= previous.items():
            raise ValueError("Changed budget inputs")
        fuel.check_program(a, False, previous["plan"])
        return
    t = time.monotonic()
    trial = power_budget.solve(a, pair, extra, MARGIN)
    record = info | dict(plan=trial | dict(wall_s=time.monotonic() - t))
    fuel.check_program(a, False, record["plan"])
    print(
        key,
        i,
        extra,
        round(record["plan"]["wall_s"], 1),
        allowed(trial, pair[0]),
        trial["readings"][-1]["scalar_Ns"] if trial["readings"] else trial["attempts"][-1]["discard"],
    )
    out.mkdir(parents=True, exist_ok=True)
    stage = path.with_suffix(".part")
    pack(stage, record)
    stage.replace(path)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("key", choices=ORDER)
    p.add_argument("i", type=int, choices=range(26))
    p.add_argument("extra", type=int, choices=OPTIONS)
    p.add_argument("out", type=Path)
    p.add_argument("--folder", type=Path)
    solve(**vars(p.parse_args()))
