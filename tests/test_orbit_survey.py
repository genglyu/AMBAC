"""Regression tests for the blind wheel test, selection and branch accounting."""

import gzip
import json
from copy import deepcopy

import pytest

from viewer.orbit import measure as m


@pytest.fixture(scope="module")
def examples():
    with gzip.open(m.DATA / "test" / "ball.json.gz") as f:
        return {r["name"]: r for r in json.load(f)["samples"]}


def test_separate_splits_and_repeated_deadlines():
    groups = []
    for training, n in [(True, 2158), (False, 1660)]:
        jobs = [r for key in m.ORDER for _, r in m.design(key, training)]
        assert len(jobs) == n
        assert all((job["angle"] == 30) == training for job in jobs)
        seeds = {job["seed"] for job in jobs}
        assert len(seeds) == (806 if training else 620)
        groups.append(seeds)
    assert groups[0].isdisjoint(groups[1])


def test_sensor_evidence(examples):
    r = deepcopy(examples["left-00-10"])
    estimate = m.probe("ball", r["request"], r)
    assert estimate["fit"] == "left"
    r["estimate"]["validation"] += 1
    with pytest.raises(ValueError, match="fourth probe"):
        m.probe("ball", r["request"], r)
    r["estimate"]["observed"].pop()
    with pytest.raises(ValueError, match="sensor window"):
        m.probe("ball", r["request"], r)


def test_wrong_mass_or_extra_candidate(examples):
    r = deepcopy(examples["supplyR-12-18"])
    r["truth"]["kg"] -= 200
    with pytest.raises(ValueError, match="condition"):
        m.probe("ball", r["request"], r)
    r["truth"]["kg"] += 200
    r["estimate"]["scores"].append({"kind": "twin", "kg": r["truth"]["kg"]})
    with pytest.raises(ValueError, match="family"):
        m.probe("ball", r["request"], r)


def test_outside_family_and_unavailable(examples):
    twin = deepcopy(examples["twin-03-18"])
    assert m.probe("ball", twin["request"], twin)["fit"] == "fit"
    twin["selection"] = "active"
    with pytest.raises(ValueError, match="without evidence"):
        m.probe("ball", twin["request"], twin)
    row = examples["intact-07-6"]
    m.verify("ball", row, m.read(m.PRIOR))
    assert not row["selection"] and not row["ticks"]
    for b in m.BASES:
        assert m.measure(row, b) is None


def test_predictions_have_no_measured_state_or_truth(examples):
    row = deepcopy(examples["light-01-6"])
    m.verify("ball", row, m.read(m.PRIOR))
    x = m.feature("ball", row)
    row.pop("truth")
    row.pop("selection")
    row["review"].pop("check")
    row["request"] = {k: row["request"][k] for k in ["deadline", "axis"]}
    for b in row["branches"].values():
        b.pop("measured")
    assert x == m.feature("ball", row)


@pytest.mark.parametrize(
    "field,value,reason",
    [
        ("predicted", 1.0, "score"),
        ("ask", False, "request"),
        ("check", None, "audit"),
    ],
)
def test_rehearsal_required(examples, field, value, reason):
    row = deepcopy(examples["light-01-6"])
    row["review"][field] = value
    with pytest.raises(ValueError, match=reason):
        m.verify("ball", row, m.read(m.PRIOR))


def test_deadline_and_no_unconditional_reuse(examples):
    row = deepcopy(examples["light-01-6"])
    assert m.strategy(row, True) == "nominal"
    row["review"]["check"]["settled_s"] = 6 + 1 / 120
    assert m.strategy(row, True) == "active"
    with pytest.raises(ValueError, match="Unverified"):
        m.verify("ball", row, m.read(m.PRIOR))


@pytest.mark.parametrize("k,v", [("settled_s", 0.0), ("spin", 1), ("impulse_Ns", -1)])
def test_positive_time_and_both_terminal_conditions(examples, k, v):
    row = deepcopy(examples["intact-00-6"])
    row["branches"]["active"]["measured"][k] = v
    with pytest.raises(ValueError, match="Invalid"):
        m.verify("ball", row, m.read(m.PRIOR))


def test_full_summary_and_equal_effort():
    study = m.read(m.SUMMARY)
    assert study["csv"] == m.file_digest(m.TABLE)
    assert study["model"] == m.file_digest(m.PRIOR)
    assert study["script"] == m.file_digest(m.HERE / "measure.py")
    for part, count in [("train", 676), ("test", 520)]:
        assert study[part]["tasks"] == count
        for key in m.ORDER:
            assert study["sources"][part][key] == m.file_digest(m.DATA / part / (key + ".json.gz"))
        for item in study[part]["deadlines"].values():
            for method in item["methods"].values():
                assert sum(method[k] for k in ["deferred", "late", "unsettled", "on_time"]) == count
            if part == "test":
                b = item["methods"]
                assert b["equalCount"]["extra"] == b["learned"]["extra"]
                assert b["reviewAll"]["extra"] >= b["learned"]["extra"]
