"""Delayed 16-axis closed-loop control. Check causality, accuracy and failure cases."""

import csv
from dataclasses import replace

import numpy as np
import pytest

from ambac.course import read
from ambac.tracking import OUT, SAMPLE_MS, SWITCH_MS, Trial, schedule, trial
from ambac.tracking_study import experiments


def test_smooth_edits_and_no_lookahead(tmp_path):
    h = schedule(1600, 1.6)
    np.testing.assert_allclose(h[:, [0, -1]], [[0, 1], [0, 0], [0, 0]], atol=1e-13)
    base = Trial(load="heavy")
    turn = replace(base, offset_deg=3.0)
    s = trial(turn, True, out=tmp_path)
    assert s["valid"] and s["arrived"]
    assert s["reserve"] >= 0.1 and s["propellant_kg"] == 0
    assert s["hold_error_deg"] < 0.001 and s["hold_omega_deg_s"] < 0.001
    assert s["duration_s"] == pytest.approx(4.32)
    obs = read(tmp_path / (turn.name + ".json"))
    history = obs["history"]
    assert len(history) == 94
    assert all(h["receive_ms"] - h["sample_ms"] == 80 for h in history)
    assert all(h["command_ms"] - h["receive_ms"] == SAMPLE_MS and h["end_ms"] <= 4000 for h in history)
    assert all(h["receive_ms"] >= 80 for h in history)
    with np.load(tmp_path / (turn.name + ".npz")) as x, np.load(OUT / (base.name + ".npz")) as old:
        # New target arrives at 1.12 s. No motion due to it is possible until
        # the following cycle, which starts 40 ms later.
        same = x["t"] <= (SWITCH_MS + SAMPLE_MS) / 1000
        np.testing.assert_allclose(x["qpos"][same], old["qpos"][same], atol=1e-9, rtol=0.0)
        assert np.max(abs(x["qpos"][-1] - old["qpos"][-1])) > 0.01
        assert not x["jet_force"].any()
        assert np.linalg.norm(x["H"], axis=1).max() < 1.0e-2
        np.testing.assert_array_equal(x["qpos"][-1], x["hold"][0, 1 : x["qpos"].shape[1] + 1])
        np.testing.assert_array_equal(x["qvel"][-1], x["hold"][0, -x["qvel"].shape[1] :])


def test_fixed_joint_controller_vs_attitude_feedback():
    baseline = trial(Trial(load="heavy", feedback=False))
    assert baseline["valid"] and not baseline["arrived"]
    assert 1.0 < baseline["hold_error_deg"] < 2.0
    assert baseline["updates"] == 0
    feedback = trial(Trial(load="heavy"))
    assert feedback["arrived"] and feedback["hold_error_deg"] < baseline["hold_error_deg"] / 1000.0
    assert feedback["peak_rate_deg_s"] < 90.0 and feedback["min_clearance_m"] > 0


def test_paired_noise_strict_thresholds_and_reproducible_failures(tmp_path):
    plain = Trial(load="heavy", offset_deg=3.0, noise_deg=0.005, seed=2473)
    smoothed = replace(plain, average=True)
    old = read(OUT / (plain.name + ".json"))["stats"]
    s = trial(smoothed, True, out=tmp_path)
    assert 0.001 < s["hold_error_deg"] < old["hold_error_deg"]
    assert not s["arrived"] and s["valid"]
    with (
        np.load(tmp_path / (smoothed.name + ".npz")) as clean,
        np.load(OUT / (plain.name + ".npz")) as raw,
    ):
        same = raw["t"] < 3.66
        np.testing.assert_allclose(raw["qpos"][same], clean["qpos"][same], atol=1e-8, rtol=0.0)
    audit = read(OUT / "audit.json")
    assert audit["raw"]["count"] == audit["averaged"]["count"] == 54
    assert audit["averaged"]["median_deg"] < audit["raw"]["median_deg"]
    assert audit["averaged"]["passed"] < audit["averaged"]["count"]


def test_trial_coverage_and_step_repetition():
    desired = experiments()
    cases = {t.name for batch in desired.values() for t in batch}
    with (OUT / "summary.csv").open() as f:
        measured = list(csv.DictReader(f))
    assert {s["name"] for s in measured} == cases and len(measured) == len(cases)
    assert {s["propellant_kg"] for s in measured} == {"0.0"}
    ref = desired["refined"]
    assert len(set(ref)) == len(ref) == 86
    byname = {s["name"]: s for s in measured}
    for t in ref:
        x = byname[t.name]
        y = byname[replace(t, refine=1).name]
        assert x["arrived"] == y["arrived"] == "True"
        assert float(x["min_clearance_m"]) > 0.01 and float(y["min_clearance_m"]) > 0.01
        assert abs(float(x["hold_error_deg"]) - float(y["hold_error_deg"])) < 0.0001
    for kwargs in (
        dict(delay_ms=77),
        dict(extra_ms=-1),
        dict(noise_deg=-1),
        dict(offset_deg=3, feedback=False),
    ):
        with pytest.raises(ValueError):
            trial(Trial(**kwargs))
