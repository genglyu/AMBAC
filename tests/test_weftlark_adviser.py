"""Learned proposals must pass the same independent execution and sensing checks."""

import json
from copy import deepcopy

import numpy as np
import pytest

from ambac.twin import ROOT
from ambac.twin.control.adaptive import execution, rehearse
from ambac.twin.control.adaptive.adviser import WIDTHS, Adviser, decode, interface
from ambac.twin.control.adaptive.experience import practice
from ambac.twin.control.adaptive.features import NAMES, approximate, describe
from ambac.twin.control.adaptive.policy import Feedback, Strategy, proposal, repertoire
from ambac.twin.control.adaptive.reconstruction import derive, measurements
from ambac.twin.controller import adapt
from scripts.study.adaptive_fit import disjoint, targets
from scripts.study.adaptive_reconstruction import check_commands
from scripts.study.adaptive_teacher import actions, readout, tasks


@pytest.fixture(scope="module")
def model(adviser_files):
    def load(key):
        return Adviser.read(adviser_files / f"{key}.npz")

    return load


def sample(name):
    return json.loads((ROOT / f"examples/weftlark/{name}.json").read_text())


@pytest.mark.parametrize("mode", WIDTHS)
def test_checked_frozen_numpy_export(mode, model, adviser_files):
    a = model(mode)
    with np.load(adviser_files / f"{mode}.npz", allow_pickle=False) as export:
        assert a.identity == str(export["fingerprint"])
        assert a.record()["mode"] == mode and str(export["interface"]) == interface()
        x = np.linspace(-10, 10, len(NAMES))
        expected = np.clip(x, -8, 8)
        for i in range(len(WIDTHS[mode])):
            if i:
                expected = np.tanh(expected)
            expected = np.dot(expected, export[f"w{i}"]) + export[f"b{i}"]
        np.testing.assert_allclose(a.evaluate(x), expected, atol=1e-12, rtol=0)
    assert a.evaluate(a.mean).shape == (WIDTHS[mode][-1],)
    assert all(not x.flags.writeable for layer in a.layers for x in layer)
    assert not a.mean.flags.writeable and not a.scale.flags.writeable


@pytest.mark.parametrize(
    "field", ["w0", "interface", "mode", "scale", "training", "unused", "fingerprint"]
)
def test_model_change_invalidates_proposal(tmp_path, field, adviser_files):
    with np.load(adviser_files / "generate.npz", allow_pickle=False) as source:
        params = dict(source)
    if field in ("w0", "scale"):
        params[field].flat[0] = -1234
    else:
        params[field] = np.array("modified")
    path = tmp_path / "changed.npz"
    np.savez(path, **params)
    with pytest.raises(ValueError):
        Adviser.read(path)


@pytest.mark.parametrize("contact", [True, False])
def test_choices_and_targets_are_bounded(contact):
    original = list(repertoire(contact))
    extended = actions(contact)
    assert len(extended) == len(set(extended)) == 18
    assert extended[:6] == original
    for k in range(6):
        assert decode("linear", contact, np.eye(6)[k]) == original[k]
        assert decode("rank", contact, np.eye(6)[k]) == original[k]
    assert decode("generate", contact, [-100, 100, -100]) == original[1]
    assert decode("generate", contact, [100, -100, 100]) == original[5]
    assert decode("generate", contact, [0, 0, -100]) == proposal(contact, 20 if contact else 30, 50)
    labels = np.full((2, 18), np.inf)
    labels[0, 1] = labels[1, 5] = 1
    assert np.array_equal(targets(labels, "generate"), [[0, 1, 0], [1, 0, 1]])
    assert np.array_equal(targets(labels, "linear"), np.eye(6)[[1, 5]])
    for ticks, share in [(True, 0), (3, 0), (37, 20), (24, -1), (24, 101), (24, True)]:
        with pytest.raises(ValueError):
            proposal(contact, ticks, share)
    with pytest.raises(ValueError):
        Strategy("margin", 24, 12, False, 40)


@pytest.mark.parametrize("field", ["job", "scene", "seed", "group"])
def test_practice_and_exam_are_disjoint(field):
    a, b = [list(tasks(seed, 2)) for seed in (31, 32)]
    disjoint(a, b)
    b[2][field] = a[5][field]
    with pytest.raises(ValueError, match="Shared"):
        disjoint(a, b)


@pytest.fixture(scope="module")
def contact_trial(model):
    job = sample("force")
    return job, adapt(job, sample("rest.scene"), adviser=model("generate"))


def test_blending_uses_identical_current_dynamics_and_keeps_task(contact_trial):
    job, trial = contact_trial
    body, state, goal, force = readout(job, trial.observations)
    x = describe(body, state, goal, force)
    assert len(NAMES) == len(x) == 50
    assert np.isfinite(x).all()
    assert approximate(x).shape == (6,)
    a = Adviser.read("local")
    assert a.propose(body, state, goal, force)[0] == list(repertoire(True))[approximate(x).argmin()]
    body.reset(state)
    torques = [
        Feedback(body, state, goal, proposal(True, 20, f), force=force).action(1, state)
        for f in (0, 25, 100)
    ]
    np.testing.assert_allclose(torques[1], torques[0] * 0.75 + torques[2] * 0.25, atol=1e-8, rtol=1e-12)


def test_single_forecast_is_rederived_without_weights_from_the_log(
    contact_trial, tmp_path, monkeypatch, model
):
    job, trial = contact_trial
    r = trial.report
    assert r["weftlark"]["outcome"] == "success"
    assert r["adviser"]["candidate"] == r["selected"] == trial.plan["suggested"]
    assert r["forecasts"] == 1 and r["frame_to_advice_ms"] >= r["proposal_ms"] > 0
    assert trial.plan["predictions"][0]["outcome"] == "success"
    assert trial.plan["packets"][0]["reply"]["choice"] == r["selected"]
    with pytest.raises(ValueError, match="mix supervised"):
        practice(None, trial)
    trial.save(tmp_path / "run")
    raw = measurements(trial.observations, trial.feedback)

    def forbidden(*args, **kwargs):
        raise AssertionError("Reconstruction attempted to access a private plant")

    monkeypatch.setattr(execution, "scene_body", forbidden)
    monkeypatch.setattr(execution, "rehearse", forbidden)
    monkeypatch.setenv("WEFTLARK_REPLAY", str(tmp_path / "none"))
    rebuilt = derive(job, raw, adviser=model("generate"))
    assert rebuilt.adviser == r["adviser"] and rebuilt.selected == r["selected"]
    s = r["weftlark"]
    assert check_commands(rebuilt, tmp_path / "run/weftlark.jsonl.gz", s["run"]) == s["writes"]


@pytest.mark.parametrize("kind", ["fixed", "local", "linear", "rank", "generate"])
def test_one_nomination_still_needs_new_evidence(kind, model):
    a = Adviser.read(kind) if kind in ("fixed", "local") else model(kind)
    job = sample("adapt")
    trial = adapt(job, sample("rigid.scene"), adviser=a)
    assert trial.report["weftlark"]["outcome"] == "success"
    assert trial.report["adviser"]["mode"] == kind
    assert trial.report["forecasts"] == 1
    raw = measurements(trial.observations, trial.feedback)
    rebuilt = derive(job, raw, adviser=a)
    assert rebuilt.adviser == trial.report["adviser"]
    np.testing.assert_array_equal(
        rebuilt.arrays["estimated_qpos"], [r["estimated_qpos"] for r in trial.feedback]
    )


@pytest.mark.parametrize("new", [False, True])
def test_rejected_proposal_falls_back_to_untested_catalogue_only(monkeypatch, new, model):
    attempt = rehearse.attempt
    tried = []
    action = proposal(True, 20 if new else 16, 42 if new else 100)

    def reject(body, state, goal, choice, force):
        tried.append(choice.name)
        if choice == action:
            return dict(outcome="failure", reason="exercise fallback")
        return attempt(body, state, goal, choice, force)

    def propose(a, *args):
        return action, a.record()

    monkeypatch.setattr(Adviser, "propose", propose)
    monkeypatch.setattr(rehearse, "attempt", reject)
    trial = adapt(sample("force"), sample("rest.scene"), adviser=model("generate"))
    assert trial.report["weftlark"]["outcome"] == "success"
    assert tried[0] == action.name and trial.report["selected"] != tried[0]
    assert len(trial.plan["packets"]) == 2
    assert len(tried) == len(set(tried)) == 6 + int(new)
    assert set(tried[1:]) == {c.name for c in repertoire(True)} - {action.name}


def test_untrained_goal_and_later_revisions_require_full_forecasts(model):
    trial = adapt(
        sample("replan"),
        sample("replan.scene"),
        noise=sample("noisy"),
        seed=1797,
        adviser=model("generate"),
    )
    assert trial.report["adviser"]["skipped"] == "outside_practice"
    assert trial.report["forecasts"] == 12
    assert len(trial.plan["predictions"]) == len(trial.plan["replans"][0]["predictions"]) == 6
    assert trial.report["weftlark"]["outcome"] == "success"
    job = deepcopy(sample("force"))
    for extra in (dict(reference=True), dict(fixed_probes=True)):
        with pytest.raises(ValueError, match="Adviser"):
            adapt(job, sample("rest.scene"), adviser=model("generate"), **extra)


@pytest.mark.parametrize("field", ["weights", "candidate"])
def test_review_binds_the_model_and_the_first_forecast(contact_trial, tmp_path, field):
    from ambac.twin.control.records import check_review

    _, trial = contact_trial
    folder = tmp_path / "run"
    trial.save(folder)
    path = folder / "forecast.json"
    plan = json.loads(path.read_text())
    check_review(folder, trial.execution.manifest)
    plan["snapshot"]["adviser"][field] = "different"
    path.write_text(json.dumps(plan))
    expected = "advisory model" if field == "weights" else "generated candidate"
    with pytest.raises(ValueError, match=expected):
        check_review(folder, trial.execution.manifest)


def test_changing_the_scene_after_observation_cannot_change_the_teacher_labels(contact_trial):
    from scripts.study.adaptive_teacher import labels

    job, trial = contact_trial
    full = adapt(job, sample("rest.scene"))
    base = labels(job, trial.observations, full.plan)
    assert len(base) == 18
    assert all(a["cost"] == b["cost"] for a, b in zip(base[:6], full.plan["predictions"], strict=True))
    altered = deepcopy(full.plan)
    altered["snapshot"]["v"][0] += 1
    with pytest.raises(ValueError, match="same initial observation"):
        labels(job, trial.observations, altered)
