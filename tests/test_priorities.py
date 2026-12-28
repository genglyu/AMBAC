"""Budget, ranking and rollout invariants for the conference comparison."""

import json
from pathlib import Path

import numpy as np
import pytest

from ambac.guidance import STRAIGHT
from ambac.mission import Mission
from ambac.priorities import GOAL, METRICS, PROFILES, compare, measure, ratings, setup
from ambac.spatial import Maneuver, model

ROOT = Path(__file__).resolve().parents[1] / "results" / "film"


def test_name_ratings_and_budget():
    for key in PROFILES:
        assert sum(ratings(key).values()) == pytest.approx(1.2e6)
    reference = ratings()
    assert reference["hip_pitch_l"] > reference["shoulder_pitch_r"] > reference["elbow_l"]
    assert reference["elbow_l"] == reference["elbow_r"]
    reversed_order = Mission(GOAL, motor_caps=dict(reversed(reference.items())))
    np.testing.assert_allclose(reversed_order.ratings, setup("graded").ratings)
    for wrong in ({}, {"shoulder": 100}, dict(reference, knee_l=-1), dict(reference, knee_l=np.nan)):
        with pytest.raises(ValueError):
            Mission(GOAL, motor_caps=wrong)
    with pytest.raises(ValueError):
        model(cap=[1000.0] * 11)


def test_weak_axis_blocks_an_otherwise_valid_plan():
    before = setup("graded")
    trial = before.candidate(STRAIGHT, 1, 0.5, "jets", "test", 80)
    result = before.verify(trial, steps=400)
    caps = ratings()
    caps[result.stats["limiting_motor"]] = 100.0
    weak = Mission(GOAL, options=before.options, motor_caps=caps)
    slower = weak.candidate(STRAIGHT, 1, 0.5, "jets", "test", 80)
    assert slower.plan.duration > trial.plan.duration * 3
    with pytest.raises(AssertionError):
        weak.verify(trial, steps=400)


def test_rank_milliseconds_and_zero_work_ties():
    x = dict(id="a", duration_s=15, propellant_kg=20, positive_work_J=1e-7, peak_utilization=0.08)
    y = dict(id="b", duration_s=16, propellant_kg=15, positive_work_J=0, peak_utilization=0.05)
    z = dict(id="c", duration_s=13, propellant_kg=0, positive_work_J=10, peak_utilization=0.9)
    assert {k: v["id"] for k, v in compare([y, z, x]).items()} == dict(
        time="c", fuel="c", load="b", work="a"
    )
    with pytest.raises(ValueError):
        compare([])


def test_published_paths_execute():
    data = json.loads((ROOT / "experiment/graded/experiment.json").read_text())
    assert data["ratings_Nm"] == ratings()
    assert set(data["plans"]) == set(METRICS)
    rows = []
    for old in data["winners"]:
        run, s = measure("graded", Maneuver(**data["plans"][old["priority"]]), 800)
        assert s["peak_utilization"] == pytest.approx(
            max(s[k + "_Nm"] / v for k, v in ratings().items())
        )
        assert s["hold_s"] >= 2 and s["hold_error_deg"] < 0.001 and s["joint_closure_deg"] < 0.001
        assert run.plan.closed
        for metric in METRICS.values():
            assert s[metric] == pytest.approx(old[metric], rel=0.002, abs=1.0e-5)
        rows.append(dict(id=old["priority"], **s))
    assert all(v["id"] == k for k, v in compare(rows).items())


def test_five_airframes_and_both_zaku_references():
    for dep in ("highspy", "fcl", "clarabel"):
        pytest.importorskip(dep, reason="Install requirements-twin.txt")

    import csv

    from ambac.twin.ms_comparison import ORDER, best, scenario

    dest = ROOT / "fleet"
    fields = json.loads((dest / "fields.json").read_text())
    winners = json.loads((dest / "turns.json").read_text())
    with (dest / "verified.csv").open() as f:
        measured = [
            dict(
                x,
                within_18s=x["within_18s"] == "True",
                **{k: float(x[k]) for k in ["time_s", "fuel_kg", "work_kJ", "load"]},
            )
            for x in csv.DictReader(f)
        ]
    for name in (*ORDER, "zaku_low"):
        data = [x for x in fields if x["id"] == name]
        assert {x["mode"] for x in data} == {"instant", "swing"}
        for x in data:
            assert x["thrust_kgf"] == scenario(name)[2] and x["max_demand"] <= 1.00001
            assert x["samples"] == 2562 and x["max_residual"] < 2.0e-6
            assert 0 <= x["min_m_s2"] <= x["max_m_s2"] <= x["ideal_m_s2"] + 1e-6
        ws = [x for x in winners if x["vehicle"] == name]
        assert {x["priority"] for x in ws} == set(METRICS)
        expected = best([x for x in measured if x["vehicle"] == name])
        for row in ws:
            assert expected[row["priority"]]["id"] == row["id"]
            assert row["load"] == pytest.approx(row["peak_Nm"] / row["rating_Nm"])
            assert row["error_deg"] <= 0.001 and row["spin_deg_s"] <= 0.001 and row["hold_s"] >= 1.9999
            assert row["time_s"] <= 18 and row["margin"] > 0.00999
