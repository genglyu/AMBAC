"""Check the independent deadline experiment, feature-only ranking and paired task statistics."""

import gzip
import json
from copy import deepcopy
from types import SimpleNamespace

import numpy as np
import pytest

from ambac.twin.control.adaptive import ranker
from ambac.twin.control.gate import digest, file_digest
from scripts.conference import (
    deadline,
    deadline_summary,
    prior_training,
    ranking,
    ranking_summary,
    train_ranker,
)
from scripts.conference.media import read

DATA = train_ranker.DATA


def test_deadline_head_reproduces_from_original_labels():
    stats = read(DATA / "training_deadline.json")
    saved = read(train_ranker.DUE)
    assert file_digest(train_ranker.LABELS) == stats["sha256"]
    assert digest(saved) == stats["model"]
    assert saved["schema"] == ranker.DEADLINE_SCHEMA and saved["training"] == digest(stats["context"])
    assert stats["parameters"] == 650 and stats["normalization"] == 48
    labels = json.loads(gzip.decompress(train_ranker.LABELS.read_bytes()))
    model, report = train_ranker.make(labels, deadline=True)
    assert report["context"] == stats["context"]
    assert model["practice"] == saved["practice"]
    for k, a in model["weights"].items():
        np.testing.assert_allclose(a, saved["weights"][k], atol=1e-8, rtol=1e-7)
    np.testing.assert_allclose(report["losses"], stats["losses"], rtol=1e-7)
    check = report["held_out"]
    assert check["tasks"] == 120
    assert check["nearest"]["timely"] == 22 and check["ordered"]["timely"] == 26
    assert check["ordered"]["lookups"] == 216
    assert check["ordered"]["successful"] == check["nearest"]["successful"] == 100
    assert not deadline.guide("learned").ranker.deadline and deadline.guide("due").ranker.deadline


def test_fixed_five_directions_new_goals_and_context():
    def directions(study):
        return {
            tuple(np.round(np.array(r["request"]["goal"]["relative_rotvec_deg"]) / 30, 11))
            for r in study
        }

    practice = {tuple(np.round(u["direction"], 11)) for u in prior_training.settings()}
    earlier = directions(ranking.tasks("order"))
    current = directions(deadline.tasks("timing"))
    assert len(current) == deadline.COUNT == 600 and not current & (practice | earlier)
    assert (
        digest(deadline.context("timing", [])["inputs"])
        == "0cc5e9139e328b5ca40efa146cebe9b6a78a087bc0cfc2473a47f78bc9995c77"
    )


def test_bounds_and_score_meaning():
    y = np.array([[0.91, 0.11], [0.85, 0.65], [0.0, 0.98]])
    baseline = ranker.priority(y)
    due = ranker.priority(y, deadline=True)
    assert baseline.argmax() == 0 and due.argmax() == 1 and due[2] == 0
    book = deadline.guide("due")
    est = SimpleNamespace(
        body=SimpleNamespace(craft=SimpleNamespace(name=ranker.VEHICLES[0])),
        record={"missing": ["left_arm"]},
    )
    order = [3, 5, 8, 2, 1]
    assert book.ranker.order(book.strokes, est, np.array([0.0, 0.0, 29.0]), order) == (
        order,
        dict(skipped="outside_training_family"),
    )


def test_paired_interval_resamples_cases_in_each_cell():
    paired = deadline_summary.paired
    assert paired([0, 0], ["a", "a"])["exact_p"] == 1
    assert paired([1, -1], ["a", "b"])["percentile95"] == [0.0, 0.0]
    assert paired([1, -1], ["a", "a"])["percentile95"] == [-1.0, 1.0]
    assert paired([1] * 7, ["a"] * 7)["exact_p"] == pytest.approx(2 / 128)
    with pytest.raises(ValueError):
        paired([0, 2], ["c", "c"])


def test_paired_ordering_and_deadline_summary():
    rec = deadline_summary.read_record("timing")
    got = deadline_summary.report("timing", rec)
    ref = read(DATA / "deadline_test.json")["studies"]["timing"]
    assert got == {k: v for k, v in ref.items() if k != "sha256"}
    assert got["tasks"] == 600 and got["runs"] == 3600
    assert got["common"] == 506
    assert [
        (got["methods"][m]["timely"], got["methods"][m]["passed"]) for m in deadline.MODES
    ] == [(116, 508), (106, 506), (134, 508)]
    for m in deadline.MODES:
        method = got["methods"][m]
        assert method["by_vehicle"]["ball"]["timely"] == method["timely"]
        if m != "shared":
            assert all(d["outside_family"] == [479] for d in method["ordering"].values())
    effect = got["comparison"]["effects"]["timely"]
    assert (effect["gained"], effect["lost"]) == (23, 5)
    for key in ("original", "networks", "comparison"):
        arm = got[key]
        for metric in ("passed", "timely"):
            eff = arm["effects"][metric]
            assert (
                eff["n"] == 600
                and eff["gained"] == arm[metric]["right"]
                and eff["lost"] == arm[metric]["left"]
            )
            assert eff["gained"] + eff["lost"] == len(eff["changes"])
    r = deepcopy(next(v for v in rec["results"] if v["mode"] == "due" and "ranking" in v))
    book = deadline.guide("due")
    near, ordered = ranking_summary.orders(r, book)
    assert len(ordered) == 5 and sorted(ordered) == sorted(near)
    with pytest.raises(ValueError, match="scores"):
        ranking_summary.orders(r, deadline.guide("learned"))
    r["ranking"]["directions"].reverse()
    with pytest.raises(ValueError, match="scores"):
        ranking_summary.orders(r, book)


def test_limb_loss_estimate_skips_ranking_but_not_the_trial():
    rows = deadline_summary.read_record("timing")["results"]
    outliers = [r for r in rows if r.get("ranking", {}).get("skipped")]
    assert len(outliers) == 4
    for r in outliers:
        assert r["part"] == "upper_r" and r["case"] == 479
        book = deadline.guide(r["mode"])
        near, chosen = ranking_summary.orders(r, book)
        assert chosen == near and len(near) == 5
        ranking_summary.check_prefix(r, near)
        with pytest.raises(ValueError, match="scores"):
            ranking_summary.orders(dict(r, part="hull"), book)
        with pytest.raises(ValueError, match="outside"):
            ranking_summary.orders(dict(r, ranking={"skipped": "other"}), book)
