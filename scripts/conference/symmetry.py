"""Verify the transferred trajectories, including both members of each cost comparison."""

import argparse
import csv
from collections import Counter
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import file_digest
from scripts.conference import fuel, fuel_audit
from scripts.conference import opposite as op
from scripts.conference.media import OUT, pack, read

RESULT = OUT / "data" / "reversal.json"
TABLE = OUT / "reversal.csv"


def validated(t, programs, retests):
    direct = programs[t]
    if t not in retests:
        return direct["readings"][-1], False
    d = retests[t]
    op.check(t, programs, d)
    if d.get("discard"):
        return direct["readings"][-1], False
    a, b = d["readings"]
    if not (
        abs(b["scalar_Ns"] - op.impulse(programs[op.opposite(t)])) < 1e-5
        and b["scalar_Ns"] + op.MINIMUM <= op.impulse(direct) + 1e-5
        and max(b["path_error_m"], b["hold_error_m"]) <= 1e-4
        and b["reserve"] >= 0.01 - 1e-6
        and b["hold_speed_m_s"] <= 1e-5
        and all(
            np.isclose(a[k], b[k], rtol=1e-3, atol=1e-5)
            for k in ("scalar_Ns", "work_kJ", "torque_frac", "sweep_deg")
        )
    ):
        raise ValueError("Invalid retest")
    return b, True


def readings(menu, candidates, lower):
    if set(op.offers(menu)) != set(candidates):
        raise ValueError("Incomplete matched replays")
    for k, i, c in fuel.designs():
        if c not in fuel.BASELINES:
            continue
        slot = (k, i, c)
        values = [validated((*slot, mode), menu, candidates) for mode in fuel.ROLES]
        (r, a), (s, b) = values
        x, y = [op.impulse(menu[*slot, mode]) for mode in fuel.ROLES]
        A, B = r["scalar_Ns"], s["scalar_Ns"]
        f = lower[fuel.label(*slot)]
        if not (A > 0 and A >= f - op.MINIMUM and min(x, y) >= 0 and B >= 0):
            raise ValueError("Impossible impulse")
        yield dict(
            vehicle=k,
            axis=i,
            opposite=25 - i,
            regime=c,
            locked_was_Ns=x,
            active_was_Ns=y,
            reverse_locked=a,
            reverse_active=b,
            locked_Ns=A,
            active_Ns=B,
            saving_pct=100 * (1 - B / A),
            lower_Ns=f,
            below=B < f - op.MINIMUM,
            locked_work_kJ=r["work_kJ"],
            active_work_kJ=s["work_kJ"],
            locked_peak_kW=r["peak_power_kW"],
            active_peak_kW=s["peak_power_kW"],
        )


def stats(rows):
    a = sum(r["locked_Ns"] for r in rows)
    b = sum(r["active_Ns"] for r in rows)

    def asym(field):
        return float(
            max(abs(r[field] - rows[i // 26 * 26 + 25 - i % 26][field]) for i, r in enumerate(rows))
        )

    return dict(
        n=len(rows),
        locked_Ns=a,
        active_Ns=b,
        saving_pct=100 * (1 - b / a),
        changed_locked=sum(r["reverse_locked"] for r in rows),
        changed_active=sum(r["reverse_active"] for r in rows),
        less=sum(r["locked_Ns"] > r["active_Ns"] + op.MINIMUM for r in rows),
        more_work=sum(r["locked_work_kJ"] < r["active_work_kJ"] for r in rows),
        more_peak=sum(r["locked_peak_kW"] < r["active_peak_kW"] for r in rows),
        below=sum(r["below"] for r in rows),
        no_thrust=sum(r["active_Ns"] == 0 for r in rows),
        residuals_Ns=[asym(k) for k in ("locked_was_Ns", "locked_Ns", "active_was_Ns", "active_Ns")],
    )


def build(base=None):
    audit = fuel_audit.summary()
    if audit["replays"] != 525:
        raise ValueError("Missing forward evidence")
    menu = op.menu(fuel.documents())
    needed = op.offers(menu)
    if base:
        packets = {op.tag(t): read(base / (op.tag(t) + ".json")) for t in needed}
    else:
        packets = read(RESULT)["packets"]
        if set(packets) != {op.tag(t) for t in needed}:
            raise ValueError("Wrong candidate labels")
    trials = {t: packets[op.tag(t)] for t in needed}
    with (OUT / "fuel_floor.csv").open() as f:
        lower = {r["trial"]: float(r["floor_Ns"]) for r in csv.DictReader(f)}
    table = list(readings(menu, trials, lower))
    if base:
        with TABLE.open("w", newline="") as buf:
            w = csv.DictWriter(buf, fieldnames=list(table[0]), lineterminator="\n")
            w.writeheader()
            w.writerows(table)
    with TABLE.open(newline="") as buf:
        for actual, expected in zip(csv.DictReader(buf), table, strict=True):
            if actual != {k: str(v) for k, v in expected.items()}:
                raise ValueError("Different public result")
    results = {}
    for cap in fuel.BASELINES:
        subset = [r for r in table if r["regime"] == cap]
        results[cap] = dict(
            total=stats(subset),
            by_vehicle={k: stats([r for r in subset if r["vehicle"] == k]) for k in fuel.ORDER},
        )
    report = dict(
        schema="ambac.economy.reversal.1",
        code=file_digest(Path(__file__)),
        csv=file_digest(TABLE),
        attempts=len(needed),
        discarded=dict(Counter(t["discard"] for t in trials.values() if t.get("discard"))),
        summary=results,
        packets=packets,
    )
    if base:
        pack(RESULT, report)
    if report != read(RESULT):
        raise ValueError("Different transfer study")
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--create", type=Path)
    r = build(p.parse_args().create)
    for k, s in r["summary"].items():
        print(k, s["total"])
    print(r["attempts"], r["discarded"])
