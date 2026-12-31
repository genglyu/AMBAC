"""Pair runs by the actual request and recompute measured costs from telemetry."""

from __future__ import annotations

import json
from itertools import product
from math import isclose
from statistics import mean

from .qualify import FLEET, PREFERENCES

POLICIES = ("mixed-normal", "mixed-fast", "pure-normal", "pure-fast", "fixed-normal", "fixed-fast")
PRIOR = ("prior-normal", "prior-fast")
TESTS = tuple(PREFERENCES)
CUBE = [list(u) for u in product((-1, 0, 1), repeat=3) if any(u)]
EXAMPLES = dict(rx78=(21, 1), zaku=(21, 0), ball=(11, 0), zeong=(21, 0), oggo=(5, 1))


def read(path):
    return json.loads(path.read_text())


SEEDS = {"practice": 931129, "held": 71801209, "novel": 316274011}
LARGE = {"middle": 60, "long": 90, "novel": 75}


def axes(group):
    if group not in SEEDS:
        return CUBE
    # Reconstruct requests independently of the JS generator. Retain
    # the previous 24 as a separate development set after retuning.
    s = SEEDS[group]

    def coordinate():
        nonlocal s
        s = (1664525 * s + 1013904223) % 2**32
        return s / 2**31 - 1

    return [[coordinate() for _ in range(3)] for _ in range(24)]


def first_solver(choice, onset):
    """Classify the first decision only. Execution can subsequently change plans."""
    if not choice:
        return "below_onset" if onset is None else "unrecorded"
    if choice.get("retimed"):
        return "retimed"
    if choice.get("tuned") or choice.get("refit"):
        return "refit"
    if choice["task"] in ("stroke", "swing"):
        return "generated"
    if choice.get("source") == "replay":
        return "catalogue"
    if choice.get("source") == "forecast" or choice["task"] == "limbs":
        return "forecast"
    return "unrecorded"


def row(src, r, ticks):
    duration = r["settled_s"]
    if duration is not None:
        assert 0 < duration <= ticks / 120 - 0.5 and r["end_deg"] <= 0.5 and r["rate_deg_s"] <= 0.5
        assert 0 < r["angular_entry_s"] <= duration and r["dv_m_s"] <= r["tail_peak_m_s"] + 1e-10
        assert r["tail_peak_m_s"] <= 0.05 + 1e-10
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
    source = first_solver(choice, r["onset_s"])
    # This independent classification is also what the pilot saw in the HUD.
    assert bool(choice) == (r["selections"] > 0) == (r["decision_s"] is not None)
    assert r["initial_source"] == (source if choice else None)
    return dict(
        mass_kg=mass,
        angular_entry_s=r["angular_entry_s"],
        settled_s=duration,
        braking_delay_s=None if duration is None else duration - r["angular_entry_s"],
        tail_peak_m_s=r["tail_peak_m_s"],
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
        final_angle_deg=r["end_deg"],
        rate_deg_s=r["rate_deg_s"],
        overlap_s=r["concurrent_s"],
        priced=r["priced"],
        chosen=choice.get("task"),
        first_solver=source,
        estimate_s=choice.get("duration_s"),
        refit=bool(choice.get("tuned")),
        prior_trial_s=choice.get("trial_s"),
    )


def read_set(folder, group, policy, k, src):
    raw = read(folder / group / (k + "-" + policy + ".json"))
    assert raw["vehicle"] == k and raw["urdf"] == src["urdfHash"]
    assert raw["layout"] == {"held": "blind", "practice": "extra", "novel": "unseen"}.get(group, "cube")
    assert raw["dt_s"] == 1 / 120
    assert (raw["degrees"], raw["ticks"]) == ((LARGE[group], 7200) if group in LARGE else (30, 2160))
    if group == "weights":
        assert (raw["branch"], raw["mode"]) == ("mixed", "normal")
        assert [raw["weights"][k] * 100 for k in ("time", "attitude", "work", "fuel")] == PREFERENCES[
            policy
        ]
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
        first_solver={
            s: sum(r["first_solver"] == s for r in rows)
            for s in sorted({r["first_solver"] for r in rows})
        },
        settled=len(valid),
        velocity_later=sum(r["braking_delay_s"] > 0 for r in valid),
        longest_braking_delay_s=max((r["braking_delay_s"] for r in valid), default=None),
        used_jets=sum(r["propellant_kg"] > 1e-8 for r in valid),
        concurrent=sum(r["overlap_s"] > 0 for r in valid),
        refit=sum(r["refit"] for r in valid),
        from_trial=sum(r["prior_trial_s"] is not None for r in valid),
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


def measured_loss(r, weights, watts, speed):
    a, b, c, d = weights
    assert r["settled_s"] and sum(weights) == 100
    return (
        a * r["settled_s"] / 3
        + b * r["deviation_deg"] / 30
        + c * 1000 * r["work_kJ"] / watts
        + d * r["propellant_kg"] * speed / r["mass_kg"]
    ) / 100


def sensitivity(fleet, records, standard):
    """Re-solving compared with choosing the best of five measured flights after the fact."""
    result = {}
    for policy, weights in PREFERENCES.items():
        if max(weights) == 100:
            continue
        changes = []
        for key, approaches in records.items():
            watts = fleet[key]["motors"]["combined_W"]
            speed = fleet[key]["propellant"]["effective_m_s"]

            for i, flight in enumerate(approaches[policy]):
                previous = [
                    standard[key]["mixed-normal"][i],
                    *[approaches[name][i] for name in ("time", "work", "fuel", "attitude")],
                ]
                best = min(measured_loss(r, weights, watts, speed) for r in previous)
                changes.append(measured_loss(flight, weights, watts, speed) - best)
        result[policy] = dict(
            attempts=len(changes),
            lower=sum(x < -1e-8 for x in changes),
            equal=sum(abs(x) <= 1e-8 for x in changes),
            higher=sum(x > 1e-8 for x in changes),
            mean_change=mean(changes),
        )
    return result


def joint_comparison(records, mode, baseline):
    """Only count observed overlap. Keep no-thrust choices and unpaired cases distinct."""
    matched, by_vehicle = [], {}
    shared = closed = other = observed = 0
    for key, approaches in records.items():
        count = 0
        for a, b in zip(approaches["mixed-" + mode], approaches[baseline + "-" + mode], strict=True):
            if not a["settled_s"]:
                continue
            observed += int(a["overlap_s"] > 0)
            if not b["settled_s"]:
                continue
            shared += 1
            if a["overlap_s"] > 0:
                assert a["propellant_kg"] > 0
                matched.append((a, b))
                count += 1
            elif a["propellant_kg"] == 0:
                closed += 1
            else:
                other += 1
        by_vehicle[key] = count
    assert len(matched) + closed + other == shared
    within = {}
    if matched:
        for name in ("settled_s", "work_kJ", "propellant_kg", "loss"):
            values = [(a[name], b[name]) for a, b in matched]
            within[name] = dict(
                joint_mean=mean(a for a, _ in values),
                baseline_mean=mean(b for _, b in values),
                joint_lower=sum(a < b - 1e-8 for a, b in values),
                same=sum(abs(a - b) <= 1e-8 for a, b in values),
                joint_higher=sum(a > b + 1e-8 for a, b in values),
            )
    return dict(
        observed=observed,
        both_settled=shared,
        closed_in_pair=closed,
        other_in_pair=other,
        joint_in_pair=len(matched),
        joint_in_pair_by_vehicle=by_vehicle,
        metrics_for_paired_simultaneous_motion=within,
    )


# Concatenate matched requests only once. Exclude the preference sweep
# and the ablation policies, which repeat requests from these six sets.
def primary_requests(details):
    return {
        k: {
            p: [
                row
                for name, block in details.items()
                if name != "weights"
                for row in block["runs"][k][p]
            ]
            for p in POLICIES
        }
        for k in FLEET
    }


def overview(details):
    batches = primary_requests(details)
    fleet = {p: [x for k in FLEET for x in batches[k][p]] for p in POLICIES}
    modes = [
        pairs(fleet, "mixed-fast", "mixed-normal", key)
        for key in ("settled_s", "loss", "propellant_kg", "work_kJ", "deviation_deg")
    ]
    return dict(
        groups=[k for k in details if k != "weights"],
        requests=len(fleet["mixed-normal"]),
        vehicles={key: {p: summary(x) for p, x in v.items()} for key, v in batches.items()},
        fleet={k: summary(v) for k, v in fleet.items()},
        fast_comparison=modes,
        actual_joint={
            mode: {policy: joint_comparison(batches, mode, policy) for policy in ("pure", "fixed")}
            for mode in ("normal", "fast")
        },
    )


def compile_turns(folder, fleet):
    evidence, details = {}, {}
    for group, policies in (
        ("grid", POLICIES),
        ("held", POLICIES),
        ("practice", POLICIES),
        ("middle", POLICIES),
        ("novel", POLICIES),
        ("long", POLICIES),
        ("weights", TESTS),
    ):
        if group in LARGE:
            policies += PRIOR
        combined = {p: [] for p in policies}
        section = {"directions": len(axes(group)), "vehicles": {}}
        section.update(angle_deg=LARGE.get(group, 30), window_s=60 if group in LARGE else 18)
        if group in SEEDS:
            section.update(
                seed=SEEDS[group], distribution="three uniform coordinates in [-1, 1), normalized"
            )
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
        if group != "weights":
            section["actual_joint"] = {
                mode: {
                    baseline: joint_comparison(records, mode, baseline) for baseline in ("fixed", "pure")
                }
                for mode in ("normal", "fast")
            }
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
        if group in LARGE:
            for policy in PRIOR:
                assert all(r["prior_trial_s"] is None for r in combined[policy])
                for metric in ("settled_s", "loss"):
                    section["paired"].append(
                        pairs(combined, policy.replace("prior", "mixed"), policy, metric)
                    )
        if group == "weights":
            section["preferences"] = PREFERENCES
            section["resolved"] = sensitivity(fleet, records, details["grid"]["runs"])
        evidence[group] = section
        details[group] = dict(
            axes=axes(group), runs=records, angle=section["angle_deg"], window=section["window_s"]
        )
    details["weights"]["preferences"] = PREFERENCES
    details["weights"]["resolved"] = evidence["weights"]["resolved"]
    return evidence, details
