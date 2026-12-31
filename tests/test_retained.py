"""Two-step admission, bounded proposals and replay for the sensor-driven learning study."""

from copy import deepcopy

import numpy as np
import pytest

from ambac.twin.control.adaptive.features import approximate
from ambac.twin.control.adaptive.policy import repertoire
from ambac.twin.control.gate import digest
from ambac.twin.control.learning import short
from ambac.twin.control.learning.bank import Bank, check_pair
from ambac.twin.control.learning.long import similar
from ambac.twin.control.retained import DATA as BANK_DATA
from ambac.twin.control.retained import load_bank, proposer
from scripts.conference.learning import archive, evaluate, tasks


def exercise():
    return [
        dict(
            trial="p",
            index=0,
            step_us=step,
            run=str(step),
            suite="drill",
            inputs="i",
            scope="local",
            receipt="unknown",
            mode="practice",
            rebuilt=True,
            failed=[],
            evidence=digest(step),
            outcome="success",
            writes=1,
            metrics={"cutoff_s": 1.4},
        )
        for step in (5000, 2500)
    ]


@pytest.mark.parametrize(
    ("key", "value"),
    [
        ("step_us", 5000),
        ("trial", "x"),
        ("inputs", "j"),
        ("index", 1),
        ("mode", "transfer"),
        ("suite", "sphere"),
        ("receipt", "success"),
        ("run", "5000"),
        ("evidence", digest(5000)),
        ("rebuilt", False),
        ("failed", ["rate"]),
        ("writes", 0),
    ],
)
def test_require_distinct_verified_practice(key, value):
    pair = exercise()
    assert check_pair(pair)
    pair[-1][key] = value
    with pytest.raises(ValueError):
        Bank("local").advance(pair)


@pytest.mark.parametrize("outcome", ["failure", "unknown"])
def test_incomplete_never_learned_or_zero(outcome):
    pair = exercise()
    pair[0].update(outcome=outcome)
    initial = Bank("local")
    next_bank = initial.advance(pair)
    assert not initial.history and len(next_bank.history) == 1
    assert not next_bank.entries
    assert archive.times(pair) is None
    with pytest.raises(ValueError):
        next_bank.advance(pair)
    assert Bank.read(next_bank.export()) == next_bank


def test_prediction_clock_and_equal_sensor_inputs():
    pair = exercise()
    pair[-1]["metrics"]["cutoff_s"] = 1.44
    assert archive.times(pair) == 1.44
    pair[0]["metrics"]["cutoff_s"] = 0
    with pytest.raises(ValueError):
        archive.times(pair)
    complete = [dict(outcome="success", **{k: 1 for k in evaluate.PAIRED}) for _ in range(4)]
    evaluate.same_input(complete)
    for k in evaluate.PAIRED:
        with pytest.raises(ValueError):
            evaluate.same_input([*complete, complete[0] | {k: 2}])


@pytest.mark.skipif(
    not (BANK_DATA / "bank-local.json.gz").is_file(),
    reason="Requires the original paired practice archive",
)
def test_centered_correction_and_unloaded_fallback():
    bank = load_bank("local")
    assert len(bank.history) == 240 and len(bank.entries) == 96
    learner = short.FeedbackPrior.build(bank.entries)
    x = np.array(bank.entries[0]["key"])
    assert learner.weights.shape == (160,) and not learner.weights.flags.writeable
    np.testing.assert_allclose(short.basis(tuple(x)).sum(0), 0, atol=1e-12)
    i, a = short.propose(x, learner.weights)
    assert 0 <= i < 6 and a["applied"] and abs(sum(a["gain"])) < 1e-10
    x[8:11] = 0
    i, a = short.propose(x, learner.weights)
    assert not a["applied"] and not any(a["gain"]) and i == np.argmin(approximate(x))
    x[10] = float("nan")
    with pytest.raises(ValueError):
        short.propose(x, learner.weights)


@pytest.mark.skipif(
    not (BANK_DATA / "bank-local.json.gz").is_file(),
    reason="Requires the original paired practice archive",
)
def test_delta_not_changed_by_common_cost():
    x = np.array(load_bank("local").entries[-1]["key"])
    scores = [dict(action=k.name, cost=i, outcome="success") for i, k in enumerate(repertoire(True))]
    y = short.residual(x, scores)
    np.testing.assert_allclose(short.residual(x, [r | dict(cost=r["cost"] + 22) for r in scores]), y)
    with pytest.raises(ValueError):
        short.residual(x, scores[::-1])
    scores[1]["outcome"] = "failure"
    assert short.residual(x, scores) is None


@pytest.mark.skipif(
    not (BANK_DATA / "bank-local.json.gz").is_file(),
    reason="Requires the original paired practice archive",
)
def test_tampering_and_regime_mismatch():
    d = load_bank("local").export()
    orig = deepcopy(d)
    d["entries"][0]["delta"][0] += 1
    with pytest.raises(ValueError):
        Bank.read(d)
    d["identity"] = digest({k: v for k, v in d.items() if k != "identity"})
    with pytest.raises(ValueError, match="lineage"):
        Bank.read(d)
    with pytest.raises(ValueError):
        proposer(Bank.read(orig), tasks.design()["sphere", "large", 1]["request"])


def test_retrieval_requires_direction_and_vehicle():
    item = dict(name="ball_ms_crown", axis=[1.0, 0.0, 0.0], side="left_arm", direction=3)
    rows = [item, item | dict(axis=[1, 0.08, 0]), item | dict(side="right_arm")]
    assert not similar(rows, "zeong_ms_wire", np.array([1.0, 0.0, 0.0]))
    assert not similar(rows, "ball_ms_crown", np.array([0.0, 1.0, 0.0]))
    kept = similar(rows, "ball_ms_crown", np.array([1.0, 0.0, 0.0]))
    assert len(kept) == 2
    assert kept["ball_ms_crown", "left_arm", 3][1] == 0


def test_split_unique_commands_and_held_back_scales():
    design = tasks.design()
    assert len(design) == 1036
    assert len({digest(e["request"]["goal"]) for e in design.values()}) == len(design)
    for (suite, scope, _), r in design.items():
        if scope == "large":
            d = np.linalg.norm(r["request"]["goal"]["relative_rotvec_deg"])
            assert abs(d - 30) < 1e-8 if suite == "drill" else (22 <= d <= 28 or 32 <= d <= 38)


@pytest.mark.skipif(
    not (BANK_DATA / "bank-large.json.gz").is_file(),
    reason="Requires the original large practice archive",
)
def test_large_bank_does_not_copy_commands_or_change_unrelated_entries():
    bank = load_bank("large")
    assert len(bank.entries) == 132 and len(bank.history) == 156
    data = bank.export()
    assert all(
        set(e)
        == {
            "name",
            "side",
            "axis",
            "direction",
            "coefficients",
            "schema",
            "loss",
            "payload",
            "elapsed",
            "calibration",
            "survey",
        }
        for e in bank.entries
    )
    task = tasks.design()["nearby", "large", 4]
    advice = proposer(bank, task["request"])
    assert advice.ranker.rule == "transfer" and advice.ranker.matches
    assert bank.export() == data
    assert all(k[0] == task["request"]["state"]["vehicle"] for k in advice.ranker.matches)
    opposite = task["request"] | dict(goal=dict(relative_rotvec_deg=[0, 0, 16]))
    assert proposer(bank, opposite).ranker is None
    with pytest.raises(ValueError):
        proposer(bank, tasks.design()["drill", "local", 3]["request"])
    with pytest.raises(ValueError):
        bad = deepcopy(data)
        bad["entries"][0]["schema"] = "broken"
        Bank.read(bad)


@pytest.mark.skipif(
    not (BANK_DATA / "bank-local.json.gz").is_file(),
    reason="Requires the original paired practice archive",
)
def test_same_short_adviser_without_access_to_hidden_conditions():
    bank = load_bank("local")
    jobs = [tasks.design()["sphere", "local", i]["request"] for i in range(5)]
    assert len({proposer(bank, j).identity for j in jobs}) == 1
    with pytest.raises(ValueError):
        proposer(bank, jobs[0] | {"scene": {"limbs": {"left_arm": "missing"}}})
