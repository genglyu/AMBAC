"""Pair runs by the actual request and recompute measured costs from telemetry."""

from __future__ import annotations

import json
from itertools import product
from math import isclose
from statistics import mean

from .qualify import FLEET

POLICIES = ("mixed-normal", "mixed-fast", "pure-normal", "pure-fast", "fixed-normal", "fixed-fast")
TESTS = ("time", "work", "fuel", "attitude")
CUBE = [list(u) for u in product((-1, 0, 1), repeat=3) if any(u)]
EXAMPLES = dict(rx78=(21, 1), zaku=(21, 0), ball=(11, 0), zeong=(21, 0), oggo=(5, 1))


def read(path):
    return json.loads(path.read_text())


def axes(group):
    if group != "held":
        return CUBE
    # Independent reconstruction of the 24 held-out requests. The seed
    # 451618 used in development is deliberately absent from this group.
    s = 931129

    def coordinate():
        nonlocal s
        s = (1664525 * s + 1013904223) % 2**32
        return s / 2**31 - 1

    return [[coordinate() for _ in range(3)] for _ in range(24)]


def row(src, r, ticks):
    duration = r["settled_s"]
    if duration is not None:
        assert 0 < duration <= ticks / 120 - 0.5 and r["end_deg"] <= 0.5 and r["rate_deg_s"] <= 0.5
        assert not r["overloads"] and r["excess_deg"] < 1e-5 and r["extra_ok"]
        assert r["peak_m"] <= 0.5 + 1e-9 and r["dv_m_s"] <= 0.05 + 1e-9
        assert r["onset_s"] is not None and r["onset_s"] > 0
    positive, impulse, mass = r["positive_J"], r["impulse_Ns"], r["mass_kg"]
    limit = src["motors"]["combined_W"]
    assert mass > 0 and min(positive, impulse) >= 0
    assert isclose(impulse / src["propellant"]["effective_m_s"], r["equivalent_kg"], abs_tol=1e-10)
    assert 0 <= r["peak_W"] <= limit + 1e-4 and r["single_W"] <= src["motors"]["joint_W"] + 1e-4
    # Compare achieved trajectories under one shared diagnostic objective,
    # including the trajectories chosen for speed alone.
    cost = (
        duration / 6 + 0.2 * r["off_axis_deg"] / 30 + 0.15 * positive / limit + 0.15 * impulse / mass
        if duration is not None
        else None
    )
    choice = r["initial"] or {}
    return dict(
        mass_kg=mass,
        settled_s=duration,
        onset_s=r["onset_s"],
        decision_s=r["decision_s"],
        loss=cost,
        deviation_deg=r["off_axis_deg"],
        travel_deg=r["travel_deg"],
        work_kJ=positive / 1000,
        propellant_kg=r["equivalent_kg"],
        peak_m=r["peak_m"],
        peak_m_s=r["peak_m_s"],
        final_m_s=r["dv_m_s"],
        angle_deg=r["end_deg"],
        rate_deg_s=r["rate_deg_s"],
        overlap_s=r["concurrent_s"],
        priced=r["priced"],
        chosen=choice.get("task"),
        estimate_s=choice.get("duration_s"),
        refit=bool(choice.get("tuned")),
    )


def read_set(folder, group, policy, k, src):
    raw = read(folder / group / (k + "-" + policy + ".json"))
    assert raw["vehicle"] == k and raw["urdf"] == src["urdfHash"]
    assert raw["layout"] == ("extra" if group == "held" else "cube")
    assert raw["dt_s"] == 1 / 120
    assert (raw["degrees"], raw["ticks"]) == ((90, 7200) if group == "long" else (30, 2160))
    if group == "weights":
        assert (raw["branch"], raw["mode"]) == ("mixed", "normal") and raw["weights"][policy] == 1
    else:
        assert raw["branch"] + "-" + raw["mode"] == policy
        assert raw["weights"] == dict(attitude=0.20, work=0.15, fuel=0.15, time=0.5)
    runs = raw["trials"]
    assert [r["axis"] for r in runs] == axes(group)
    assert all(t["mass_kg"] == runs[0]["mass_kg"] for t in runs)
    for t in runs:
        if raw["branch"] == "pure":
            assert t["impulse_Ns"] == t["peak_m"] == t["dv_m_s"] == 0
        if raw["branch"] == "fixed":
            assert t["positive_J"] == 0
    return [row(src, r, raw["ticks"]) for r in runs]


def summary(rows):
    valid = [r for r in rows if r["settled_s"] is not None]
    keys = ("settled_s", "onset_s", "loss", "deviation_deg", "work_kJ", "propellant_kg", "overlap_s")
    return dict(
        attempts=len(rows),
        settled=len(valid),
        used_jets=sum(r["propellant_kg"] > 1e-8 for r in valid),
        concurrent=sum(r["overlap_s"] > 0 for r in valid),
        refit=sum(r["refit"] for r in valid),
        scored_options=sum(r["priced"] for r in rows),
        peak_m=max(r["peak_m"] for r in rows),
        final_m_s=max(r["final_m_s"] for r in rows),
        mean_if_settled={k: mean(r[k] for r in valid) if valid else None for k in keys},
    )


def pairs(branch, a, b, key):
    paired = [
        (x[key], y[key])
        for x, y in zip(branch[a], branch[b], strict=True)
        if x["settled_s"] is not None and y["settled_s"] is not None
    ]
    return dict(
        measure=key,
        left=a,
        right=b,
        paired=len(paired),
        left_lower=sum(x < y - 1e-8 for x, y in paired),
        right_lower=sum(y < x - 1e-8 for x, y in paired),
        equal=sum(abs(x - y) <= 1e-8 for x, y in paired),
        mean_left_minus_right=mean(x - y for x, y in paired) if paired else None,
    )


def compile_turns(folder, fleet):
    evidence, details = {}, {}
    for group, policies in (
        ("grid", POLICIES),
        ("held", POLICIES),
        ("long", ("pure-normal",)),
        ("weights", TESTS),
    ):
        combined = {p: [] for p in policies}
        section = {"directions": len(axes(group)), "vehicles": {}}
        if group == "held":
            section.update(seed=931129, distribution="three uniform coordinates in [-1, 1), normalized")
        records = {}
        for k in FLEET:
            runs = {p: read_set(folder, group, p, k, fleet[k]) for p in policies}
            records[k] = runs
            section["vehicles"][k] = {p: summary(v) for p, v in runs.items()}
            for p in policies:
                combined[p].extend(runs[p])
        if group == "grid":
            section["examples"] = {
                k: dict(
                    axis=CUBE[i],
                    display=POLICIES[which],
                    measured={p: records[k][p][i] for p in POLICIES},
                )
                for k, (i, which) in EXAMPLES.items()
            }
        section["fleet"] = {p: summary(v) for p, v in combined.items()}
        if group in ("grid", "held"):
            section["paired"] = [
                pairs(combined, POLICIES[a], POLICIES[b], metric)
                for a, b, metric in [
                    (0, 1, "loss"),
                    (1, 0, "settled_s"),
                    (0, 2, "loss"),
                    (1, 3, "settled_s"),
                    (0, 4, "propellant_kg"),
                    (0, 4, "settled_s"),
                    (1, 5, "settled_s"),
                ]
            ]
        evidence[group] = section
        details[group] = dict(axes=axes(group), runs=records)
    return evidence, details
