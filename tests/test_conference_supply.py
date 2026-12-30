"""The peak-power study keeps budget, seeds and censored trials explicit."""

from collections import Counter
from copy import deepcopy

import pytest

pytest.importorskip("casadi")

from scripts.conference import power_menu as menu
from scripts.conference import power_shutoff as ps
from scripts.conference import power_transfer as tr
from scripts.conference import supply


@pytest.fixture(scope="module")
def comparison():
    return menu.paired()


def test_all_initializations_share_the_same_limit_and_reference(comparison):
    assert len(comparison) == 104
    for first, second, retained in comparison:
        assert (
            first["cap_kW"]
            == {"rx78": 1380, "zaku": 976}[first["vehicle"]] * supply.LEVELS[first["budget"]]
        )
        assert first["seed"].startswith("revised/") and first["seed"].endswith("-limbs")
        assert (second is None) == (first["budget"] == "rated")
        if second:
            assert second["seed"].startswith("budget-rated-limbs/")
            for k in ("vehicle", "axis", "budget", "cap_kW", "jets_s", "jets_source"):
                assert first[k] == second[k]
        assert retained["allow_ticks"] == min(
            retained["limbs_ticks"], retained["jets_ticks"], retained["both_ticks"] or float("inf")
        )
        for r in (first, second):
            if r is None:
                continue
            for k in supply.KINDS:
                t = r[k + "_s"]
                if t is None:
                    assert r[k + "_failure"]
                    assert r[k + "_peak_power_kW"] is None
                    continue
                assert t > 0 and r[k + "_failure"] is None
                assert r[k + "_peak_power_kW"] <= r["cap_kW"] + 1e-6
                assert (r[k + "_scalar_Ns"] > 0) == (k == "both")


def test_first_cohort_all_failures_and_small_leads(comparison):
    rows = [x[0] for x in comparison]
    assert Counter(menu.gain(r) for r in rows) == {0: 54, 1: 42, 2: 3, 12: 1, -2: 1, None: 3}
    assert sum(r["limbs_s"] is None for r in rows) == 1
    assert sum(r["both_s"] is None for r in rows) == 2
    assert all(r["limbs_s"] < r["dilate_s"] for r in rows if r["limbs_s"])
    assert sum(r["shutoff_ok"] == 1 for r in rows) == 60
    assert sum(r["repair_ok"] == 1 for r in rows) == 65
    early = [r for r in rows if (menu.gain(r) or 0) > 0]
    assert len(early) == 46
    assert sum(r["shutoff_ok"] == 1 for r in early) == 9
    assert sum(r["repair_ok"] == 1 and not r["shutoff_ok"] for r in early) == 1


def test_different_seed_changes_longest_apparent_advantage(comparison):
    before, after, kept = next(
        t for t in comparison if t[0]["vehicle"] == "zaku" and t[0]["axis"] == 4 and t[1]
    )
    assert before["cap_kW"] == 488
    assert (before["limbs_s"], after["limbs_s"]) == (1.68, 1.24)
    assert before["both_s"] == after["both_s"] == 1.20
    assert menu.gain(before) == 12 and menu.gain(after) == kept["gain_ticks"] == 1
    assert before["shutoff_error_deg"] > 0.85 and after["shutoff_error_deg"] > 0.89


def test_exact_csv_exports(comparison, tmp_path):
    for filename, data in [
        (ps.CSV, [r[0] for r in comparison]),
        (tr.CSV, [r[1] for r in comparison if r[1]]),
    ]:
        out = tmp_path / filename.name
        ps.write_csv(data, out)
        assert out.read_bytes() == filename.read_bytes()


@pytest.mark.parametrize("key", ["vehicle", "axis", "budget", "cap_kW", "jets_source", "seed"])
def test_cannot_compare_different_tasks_or_duplicate_starts(comparison, key):
    a, b, _ = next(x for x in comparison if x[1])
    with pytest.raises(ValueError):
        menu.combine(a, dict(b, **{key: a[key] if key == "seed" else "other"}))


@pytest.mark.parametrize("v", [0, -0.04, 0.001, 0.501])
def test_not_a_duration(v):
    with pytest.raises(ValueError):
        menu.clock(v)


def test_passive_dilation_changes_only_the_clock():
    slot = next(iter(supply.design()))
    group = supply.load()[slot]
    bad = deepcopy(group)
    bad["dilate"]["passive_ticks"] += 1
    with pytest.raises(ValueError):
        supply.verify(slot, bad)
    bad = deepcopy(group)
    bad["both"]["settings"]["power_kw"] *= 2
    with pytest.raises(ValueError):
        supply.verify(slot, bad)
    bad = deepcopy(group)
    bad["limbs"]["readings"][1]["time_s"] = 0
    with pytest.raises(ValueError):
        supply.verify(slot, bad)


def test_counterfactual_clock_and_source_are_bound():
    slot = tr.tasks()[0]
    base = tr.load()[slot]
    assert base["counter"] is not None
    for field in ("source", "power_kw"):
        r = deepcopy(base)
        r["counter"][field] = None
        with pytest.raises(ValueError):
            tr.verify(slot, r)
    r = deepcopy(base)
    r["counter"]["off"][1]["total_s"] += 0.04
    with pytest.raises(ValueError):
        tr.verify(slot, r)
    r = deepcopy(base)
    r["limbs"]["seed"] = "wrong"
    with pytest.raises(ValueError):
        tr.verify(slot, r)


def test_same_cap_multiple_starts_do_not_replace_missing_trials(comparison):
    later = [r for _, r, _ in comparison if r]
    assert len(later) == 52
    assert Counter(menu.gain(r) for r in later) == {1: 27, 0: 22, 2: 2, None: 1}
    assert [sum(r[k + "_s"] is not None for r in later) for k in supply.KINDS] == [50, 52, 51]
    assert all(r["dilate_failure"] == "Resolution sensitivity" for r in later if r["dilate_s"] is None)
    assert [r["axis"] for r in later if r["both_s"] is None] == [10]
    for level, tally in (("rated", {0: 37, 1: 15}), ("half", {0: 30, 1: 20, 2: 2})):
        kept = [p for _, _, p in comparison if p["budget"] == level]
        assert all(p["limbs_ticks"] < p["jets_ticks"] for p in kept)
        assert Counter(p["gain_ticks"] for p in kept) == tally
    assert [(p["vehicle"], p["axis"]) for _, _, p in comparison if p["both_ticks"] is None] == [
        ("rx78", 10)
    ]
