"""Read archived decisions without a simulator, raw truth logs or a Weftlark receiver."""

import csv
from collections import Counter
from copy import deepcopy

import numpy as np
import pytest

from ambac.twin.control.adaptive.features import approximate
from ambac.twin.control.gate import digest
from ambac.twin.control.learning.short import FeedbackPrior, propose
from ambac.twin.control.retained import DATA as BANK_DATA
from ambac.twin.control.retained import load_bank
from scripts.conference.learning import archive, crossed, replication, summary, tasks
from scripts.conference.media import OUT, read


def film(name):
    return read(OUT / "replay" / f"{name}.json")


@pytest.mark.skipif(
    not (BANK_DATA / "bank-local.json.gz").is_file(),
    reason="Requires the original paired practice archive",
)
def test_independent_experiment_reports():
    v = summary.report(False)
    a, b = v["local"], v["large"]
    assert a["count"] == 240 * 2 + 400 * 8
    assert b["count"] == 156 * 2 + 240 * 8
    for run in (a, b):
        assert run["physical"] == {"unknown": run["count"]}
    assert a["drill"]["retained"] == 96
    assert b["drill"]["retained"] == 132
    z = a["sphere"]
    assert z["paired_observations"] == 398
    nom = z["states"]["nominal"]
    assert (nom["success"], nom["failure"], nom["unknown"]) == (149, 249, 2)
    for name, expected in (("six", 2406), ("local", 406), ("transfer", 406)):
        row = z["states"][name]
        assert row["success"] == 400 and row["forecasts"]["total"] == expected
    c = z["contact"]
    assert [c["ranking"][m]["agreed"] for m in ("local", "transfer")] == [122, 131]
    d = b["combined"]
    assert (d["paired_observations"], d["transfer"]["used"]) == (198, 189)
    q = d["effects"]["closest"]
    assert (q["success"]["gained"], q["success"]["lost"]) == (5, 1)
    assert (q["within_18"]["gained"], q["within_18"]["lost"]) == (0, 5)
    assert q["within_18"]["exact_p"] == pytest.approx(0.0625)
    assert (q["faster"], q["slower"]) == (59, 61)


def test_independent_cells_and_new_goals():
    batch = crossed.design()
    assert Counter(map(crossed.stratum, batch)) == {s: 10 for s in crossed.CELLS}
    goals = {digest(t["request"]["goal"]) for t in tasks.design().values()}
    fresh = {digest(t["request"]["goal"]) for t in batch}
    assert len(fresh) == len(batch) == 240
    assert not goals & fresh
    assert len({tuple(crossed.schedule(t)) for t in batch}) == 6


@pytest.mark.skipif(
    not (BANK_DATA / "bank-local.json.gz").is_file(),
    reason="Requires the original paired practice archive",
)
def test_contact_replication_keeps_all_effects():
    r = replication.report("crossed")
    assert (r["n"], r["runs"], r["paired_observations"]) == (240, 1440, 240)
    assert r["physical"] == {"unknown": 1440}
    assert set(r["methods"]) == set(crossed.MODES)
    assert [r["ranking"][m]["agreed"] for m in ("local", "transfer")] == [170, 193]
    assert all(row["success"] == 240 for row in r["methods"].values())
    f = r["effects"]["local"]
    assert f["common"] == 240
    p = f["measured"]
    delta = p["cost"]["delta"]
    assert delta["strata"] == 24
    assert (delta["decreased"], delta["increased"]) == (53, 31)
    assert delta["mean"] == pytest.approx(-0.0058115124)
    assert delta["percentile95"][1] < 0
    # Time, work, peak load and travel contribute with different signs.
    weights = {"seconds": 1, "work_kJ": 0.05, "peak_fraction": 1, "travel_rad": 0.1}
    assert sum(w * p[k]["delta"]["mean"] for k, w in weights.items()) == pytest.approx(delta["mean"])
    assert p["work_kJ"]["ratio"] > 1 > p["travel_rad"]["ratio"]


@pytest.mark.skipif(
    not (BANK_DATA / "bank-local.json.gz").is_file(),
    reason="Requires the original paired practice archive",
)
def test_reject_substitution_of_sensor_data_plan_or_execution():
    doc = archive.unpack(summary.LEARNING / "crossed.json.gz")
    bank = load_bank("local")
    first = doc["items"][0]
    for field, bad, msg in (
        ("mode", "local", "swapped"),
        ("survey_sha", "x", "observations"),
        ("step_us", 10000, "registered"),
        ("receipt", "success", "Unmatched"),
        ("evidence", first["runs"]["six"][0]["evidence"], "Reused"),
    ):
        altered = deepcopy(first)
        altered["runs"]["transfer"][0][field] = bad
        with pytest.raises(ValueError, match=msg):
            replication.check_packet("crossed", doc | {"items": [altered, *doc["items"][1:]]}, bank)
    for key in ("tasks", "sequence", "practice", "design", "seed"):
        with pytest.raises(ValueError):
            replication.check_packet("crossed", doc | {"plan": doc["plan"] | {key: "different"}}, bank)


def test_duration_fields_have_a_physical_meaning():
    for name, count in [("learning", 2956), ("crossed", 720), ("screen", 1080)]:
        with (OUT / f"{name}.csv").open(newline="") as src:
            trials = list(csv.DictReader(src))
        assert len(trials) == count
        for v in trials:
            okay = v["decision"] == "success"
            assert bool(v["cutoff_s"]) == bool(v["executed_cost_at_2500"]) == okay
            if okay:
                measured = [float(v["simulated_time_" + s]) for s in ("5000", "2500")]
                assert min(measured) > 0
                assert float(v["cutoff_s"]) == pytest.approx(round(max(measured), 6))
            assert v["within_18"] == str(int(okay and float(v["cutoff_s"]) <= 18))
            assert v["log_5000"] != v["log_2500"]


@pytest.mark.parametrize("index", [89, 233])
@pytest.mark.skipif(
    not (BANK_DATA / "bank-local.json.gz").is_file(),
    reason="Requires the original paired practice archive",
)
def test_video_scores_come_from_the_retained_controller(index):
    z = film(f"response-learning-{index}-transfer")
    d = z["decision"]
    x = np.asarray(d["features"])
    assert digest(d["features"]) == z["adviser"]["input"]
    s, p = propose(x, FeedbackPrior.build(load_bank("local").entries).weights)
    assert np.allclose(approximate(x), d["approx"])
    assert np.allclose(approximate(x) + p["gain"], d["learned"])
    assert s == np.argmin(d["learned"])
    assert d["six"][s]["action"] == z["selected"]
    local = film(f"response-learning-{index}-local")
    assert local["trial"] == z["trial"] and local["survey"] == z["survey"]
    assert local["selected"] == d["six"][np.argmin(d["approx"])]["action"]
    assert d["lines"][0] == local["evidence"] and d["lines"][-1] == z["evidence"]


@pytest.mark.parametrize("i,times", [(30, (14.28, 13.84)), (45, (13.92, 28.92)), (85, (None, 80.84))])
def test_single_arm_dynamic_replay_keeps_missing_geometry_and_corrected_clock(i, times):
    for mode, expected in zip(("closest", "transfer"), times, strict=True):
        if expected is None:
            continue
        z = film(f"observed-skill-nearby-{i}-{mode}")
        r = z["summary"]
        assert r["time"] == pytest.approx(expected)
        assert z["t"][-1] == pytest.approx(expected + 2)
        assert (
            set(z["absent"]) == {"fore_r", "upper_r"}
            if i == 45
            else set(z["absent"]) == {"fore_l", "upper_l"}
        )
        clock = r["timing"]
        assert r["ticks"] == np.ceil(clock["original_s"] * clock["dilation"] / 0.04)
        assert z["error"][-1] < 1


def test_screening_reuses_same_directions_and_counts_exhausted_search_separately():
    r = replication.report("screen")
    assert (r["n"], r["runs"], r["rebuilt"]) == (360, 2160, 1710)
    assert [
        (r["methods"][k]["success"], r["methods"][k]["within_18"])
        for k in ("catalogue", "substitute", "screen")
    ] == [(284, 49), (283, 47), (288, 51)]
    assert r["effects"]["catalogue"]["within_18"]["exact_p"] == 0.5
    assert r["effort"]["screen"]["reserve_after_exhaustion"] == 2
    doc = archive.unpack(summary.LEARNING / "screen.json.gz")
    bank = load_bank("large")
    exhausted = [
        (t["task"], v)
        for t in doc["items"]
        for v in t["runs"]["screen"]
        if v["rebuilt"] and not v["lookup_success"]
    ]
    assert len(exhausted) == 4
    for task, row in exhausted:
        assert row["used_reserve"] and row["first"] == row["reserve"]
        for key, bad in [
            ("lookup_success", True),
            ("used_reserve", False),
            ("reserve", "unknown"),
            ("last", "unknown"),
        ]:
            with pytest.raises(ValueError):
                replication.screen_evidence(task, row | {key: bad}, bank)
    with pytest.raises(ValueError):
        replication.check_packet(
            "screen", doc | {"plan": doc["plan"] | {"algorithm": "different"}}, bank
        )
