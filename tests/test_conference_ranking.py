"""Keep task splits disjoint, verify training labels, and reproduce all selected starts."""

import gzip
import json
from copy import deepcopy

import numpy as np
import pytest

from ambac.twin.control.adaptive import ranker
from ambac.twin.control.gate import digest, file_digest
from scripts.conference import prior_training, ranking, ranking_summary, train_ranker
from scripts.conference.media import read

DATA = train_ranker.DATA


def practice():
    stats = read(DATA / "training_orderer.json")
    assert file_digest(train_ranker.LABELS) == stats["sha256"]
    rows = json.loads(gzip.decompress(train_ranker.LABELS.read_bytes()))
    assert digest(rows) == stats["context"]["data"]
    assert (
        digest({k: v for k, v in rows.items() if k != "results"})
        == "e0d535e1e415efaf7f4ffc302adfaabab726fab97aa4cc5d7c8a982b02fd127f"
    )
    return rows


def test_held_out_tasks_and_model_reproduction():
    labels = practice()
    model = read(train_ranker.MODEL)
    stats = read(DATA / "training_orderer.json")
    assert digest(model) == stats["model"]
    assert digest(stats["context"]) == model["training"]
    assert stats["parameters"] == 650
    assert stats["normalization"] == 48
    assert train_ranker.NTRAIN == 480
    x, y = train_ranker.matrix(labels)
    assert x.shape == (600, 5, 24) and y.shape == (600, 5, 2)
    prior = {tuple(np.round(u["direction"], 11)) for u in prior_training.settings()}
    tests = {
        tuple(np.round(np.array(t["request"]["goal"]["relative_rotvec_deg"]) / 30, 11))
        for t in ranking.tasks("order")
    }
    assert len(prior) == 600 and len(tests) == 240 and not prior & tests
    weights, loss = train_ranker.fit(x, y)
    for k, w in weights.items():
        np.testing.assert_allclose(w, model["weights"][k], atol=1e-8, rtol=1e-7)
    np.testing.assert_allclose(loss, stats["losses"], rtol=1e-7)
    check = train_ranker.held_out(weights, x, y)
    for k in ("nearest", "ordered", "tasks", "positive"):
        assert check[k] == stats["held_out"][k]
    assert check["nearest"]["lookups"] == 235 and check["ordered"]["lookups"] == 217
    assert check["nearest"]["timely"] == 22 and check["ordered"]["timely"] == 19


def test_inconsistent_acceptance_is_not_training_data():
    row = practice()
    trial = row["results"][1]["trials"][3]
    trial["accepted"] = not trial["accepted"]
    with pytest.raises(ValueError, match="training label"):
        train_ranker.matrix(row)


@pytest.mark.parametrize("deadline", [False, True])
def test_objective_gradient_including_infeasible_and_timing(deadline):
    def objective(x, y, w):
        return train_ranker.objective(x, y, w, deadline=deadline)

    rng = np.random.default_rng(42)
    x = rng.normal(size=(31, 24))
    y = np.column_stack((rng.integers(2, size=len(x)), rng.random(len(x))))
    w = {k: rng.normal(size=s) * 0.1 for k, s in ranker.SHAPES.items() if k not in ("mean", "scale")}
    _, g = objective(x, y, w)
    for k, a in w.items():
        v = rng.normal(size=a.shape)
        eps = 1e-6
        plus = objective(x, y, w | {k: a + eps * v})[0]
        minus = objective(x, y, w | {k: a - eps * v})[0]
        assert np.sum(v * g[k]) == pytest.approx((plus - minus) / (2 * eps), abs=1e-8)
    fake = y.copy()
    fake[fake[:, 0] == 0, 1] = 500
    assert objective(x, fake, w)[0] == objective(x, y, w)[0]


@pytest.mark.parametrize("invalid", ["size", "nonfinite", "scale", "practice"])
@pytest.mark.parametrize("path", [train_ranker.MODEL, train_ranker.DUE])
def test_invalid_model_does_not_change_order(tmp_path, invalid, path):
    model = read(path)
    src = tmp_path / "fault.json"
    if invalid == "size":
        model["weights"]["V"].pop()
    elif invalid == "nonfinite":
        model["weights"]["W"][3][4] = float("nan")
    elif invalid == "scale":
        model["weights"]["scale"][7] = 0
    else:
        model["practice"] = "a different set"
    src.write_text(json.dumps(model))
    with pytest.raises(ValueError):
        ranker.Ranker.read(src, prior_training.book().practice)


def test_closed_loop_pairs_keep_same_pool():
    rec = ranking_summary.read_record("order")
    result = ranking_summary.report("order", rec)
    assert result["runs"] == 960
    ref = read(DATA / "ranking.json")["studies"]["order"]
    assert result == {k: v for k, v in ref.items() if k != "sha256"}
    row = deepcopy(next(r for r in rec["results"] if "ranking" in r))
    near, ordered = ranking_summary.orders(row)
    assert sorted(near) == sorted(ordered)
    row["ranking"]["scores"][0] += 1e-4
    with pytest.raises(ValueError, match="scores"):
        ranking_summary.orders(row)
    row["lookups"][0]["direction"] = -1
    with pytest.raises(ValueError, match="order"):
        ranking_summary.check_prefix(row, ordered)
