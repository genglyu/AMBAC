"""An unfinished transfer may get new advice, never a new write without fresh evidence."""

import json
from copy import deepcopy

import numpy as np
import pytest

from ambac.twin import ROOT
from ambac.twin.control.adaptive import execution
from ambac.twin.control.adaptive.experience import practice
from ambac.twin.control.adaptive.identify import InsufficientEvidence
from ambac.twin.control.adaptive.load_track import recheck
from ambac.twin.control.adaptive.reconstruction import derive, measurements
from ambac.twin.control.gate import ControlError, digest, replay
from ambac.twin.control.records import check_review
from ambac.twin.control.session import Supervision
from ambac.twin.controller import adapt
from scripts.study.adaptive_reconstruction import check_commands
from scripts.study.damped_contact import cases


def example(key):
    return json.loads((ROOT / "examples/weftlark" / (key + ".json")).read_text())


def push(**options):
    # Regression stimulus for a second review on the installed vehicle.
    # The paper's seed 1482 no longer requests one with the GLB inertias.
    return adapt(
        example("replan"), example("replan.scene"), noise=example("noisy"), seed=1797, **options
    )


def test_better_probe_keeps_the_original_1800_n_task_inside_local_correction_bounds():
    trial = adapt(example("force"), example("replan.scene"), noise=example("noisy"), seed=1482)
    assert trial.report["weftlark"]["outcome"] == "success"
    assert trial.report["replans"] == []
    assert trial.report["weftlark"]["writes"] == 34
    assert trial.report["weftlark"]["assessment"]["metrics"]["force_error_N"] < 25
    assert trial.report["excitation"]["shape"] == [1, -0.75, -1, 0.75]


@pytest.fixture(scope="module")
def cable_case():
    return next(
        item
        for item in cases(20270611, 8, (10,))
        if item["seed"] == 148480895 and item["scene"]["attachment"]["damping_Ns_m"] > 0
    )


@pytest.fixture(scope="module")
def cable(cable_case):
    c = cable_case
    return adapt(c["job"], c["scene"], seed=c["seed"], noise=c["noise"])


def events(result, operation):
    return [
        row["packet"]["event"]
        for row in result.execution.events
        if row["packet"]["event"]["op"] == operation
    ]


@pytest.mark.parametrize("step", [0.005, 0.0025])
def test_goal_correction_needs_a_second_forecast_and_post_advice_exposure(step):
    trial = push(step=step)
    report = trial.report
    assert report["weftlark"]["outcome"] == "success"
    assert report["weftlark"]["physical_outcome"] == "unknown"
    assert report["weftlark"]["assessment"]["metrics"]["force_error_N"] < 5
    assert report["forecasts"] == 12
    assert [p["trigger"] for p in report["replans"]] == ["force_destination"]
    assert len(events(trial, "delegate")) == 1
    requests = events(trial, "ask")
    assert [e["reason"] for e in requests] == ["model_review", "load_review"]
    assert [e["request"] for e in requests] == [1, 2]
    assert [int(e["at_ns"]) for e in requests] == [240_000_000, 800_000_000]
    resumes = events(trial, "resume")
    assert [int(e["at_ns"]) for e in resumes] == [280_000_000, 840_000_000]
    observations = events(trial, "observe")
    for advice, resume in zip(events(trial, "advise"), resumes, strict=True):
        sample = observations[resume["sample"] - 1]
        first = int(sample["sampled_ns"]) - int(sample["error_ns"])
        assert first == int(advice["at_ns"]) + 5_000_000
        assert sample["at_ns"] == resume["at_ns"]
    times = trial.series["t"]
    for t in (0.24, 0.80):
        window = (times >= t - 1e-8) & (times < t + 0.04 - 1e-8)
        assert window.sum() == round(0.04 / step)
        assert not trial.series["tau"][window].any()
    assert times[-1] == pytest.approx(1.96)
    deadline = int(events(trial, "delegate")[0]["deadline_ns"])
    assert times[-1] * 1e9 < deadline
    assert report["weftlark"]["writes"] == report["weftlark"]["acknowledgements"] == 47


def test_more_than_one_quarter_revision_reallocates_without_reusing_old_approval(cable_case):
    c = cable_case
    cable = adapt(c["job"], c["scene"], seed=c["seed"], noise=c["noise"])
    report = cable.report
    reviews = report["load_reviews"]
    initial = report["estimate"]
    assert initial["payload_kg"] < 6300
    assert reviews[0]["payload_kg"] > 1.25 * initial["payload_kg"]
    assert reviews[0]["contact"]["updated"] is False
    # The same policy can win at a very different estimated mass. Check
    # the re-evaluated physical trace rather than relying on its name.
    original = {x["candidate"]: x for x in cable.plan["predictions"]}
    revised = {x["candidate"]: x for x in cable.plan["replans"][0]["predictions"]}
    winner = report["completed_with"]
    assert revised[winner]["series_sha256"] != original[winner]["series_sha256"]
    assert revised[winner]["cost"] != original[winner]["cost"]
    assert report["weftlark"]["outcome"] == "success"
    assert report["final_estimate"]["payload_kg"] == pytest.approx(
        cable_case["scene"]["attachment"]["mass_kg"], rel=0.002
    )
    assert cable.plan["snapshot"]["estimate"]["payload_kg"] == initial["payload_kg"]
    (fresh,) = cable.plan["replans"]
    assert fresh["snapshot"]["previous"] == digest(cable.plan["packets"][-1])
    assert fresh["trigger"] == "moving_mass" and fresh["proposal_offset"] == 19
    assert fresh["snapshot"]["feedback"] == digest(cable.feedback[:14])
    auxiliary = fresh["snapshot"]["estimate"]["acceleration_fit"]
    assert auxiliary["updated"] and auxiliary["measured_intervals"] == 14
    assert auxiliary["check_force_error_N"] < 4 * auxiliary["check_force_sigma_N"]
    assert recheck(cable.observations, [{"frames": row["frames"]} for row in cable.feedback]) == reviews
    assert practice(None, cable)["entries"][0]["strategy"] == report["completed_with"]


def test_rebuild_reallocation_from_raw_streams_then_compare_to_the_platform(
    cable, cable_case, tmp_path, monkeypatch
):
    cable.save(tmp_path)
    assert replay(tmp_path) == cable.execution.summary
    assert len(check_review(tmp_path, cable.execution.manifest)) == 2

    def forbidden(*args, **kwargs):
        raise AssertionError("Sensor-only decisions cannot use a live trial or its advice")

    monkeypatch.setattr(execution, "scene_body", forbidden)
    monkeypatch.setattr(execution, "renew", forbidden)
    monkeypatch.setattr(execution, "AdaptiveSession", forbidden)
    raw = measurements(cable.observations, cable.feedback)
    assert "moving_mass" not in json.dumps(raw)
    rebuilt = derive(cable_case["job"], raw)
    assert rebuilt.final_estimate == cable.report["final_estimate"]
    assert rebuilt.phase(18) == cable.report["selected"]
    assert rebuilt.phase(19) == cable.report["completed_with"]
    np.testing.assert_array_equal(rebuilt.arrays["at_ns"][18:20], [760_000_000, 840_000_000])
    assert rebuilt.replans[0]["estimate"] == cable.plan["replans"][0]["snapshot"]["estimate"]
    for item in cable.plan["replans"][0]["predictions"]:
        assert (
            rebuilt.replans[0]["predictions"][item["candidate"]]["series_sha256"]
            == item["series_sha256"]
        )
    assert check_commands(rebuilt, tmp_path / "weftlark.jsonl.gz", cable.execution.summary["run"]) == 47
    missing = deepcopy(raw)
    del missing["feedback"][14]
    with pytest.raises(ControlError):
        derive(cable_case["job"], missing)


@pytest.mark.parametrize("field", ["history", "prior", "model", "copy", "branch", "offset", "time"])
def test_each_renewal_is_bound_to_its_own_forecast_and_sensor_prefix(cable, tmp_path, field):
    cable.save(tmp_path)
    plan = deepcopy(cable.plan)
    new = plan["replans"][0]
    if field == "history":
        samples = deepcopy(cable.feedback)
        samples[13]["accel_m_s2"][0] += 1
        (tmp_path / "feedback.json").write_text(json.dumps(samples))
    elif field == "prior":
        new["snapshot"]["previous"] = "0" * 64
    elif field == "model":
        new["snapshot"]["model_xml_sha256"] = "0" * 64
    elif field == "copy":
        assert "estimated_model_xml" not in new
        new["estimated_model_xml"] = "old model"
    elif field == "offset":
        new["proposal_offset"] -= 1
    elif field == "time":
        new["at_ns"] += 1
    else:
        new["predictions"][1]["cost"] = -10.0
    (tmp_path / "forecast.json").write_text(json.dumps(plan))
    with pytest.raises(ValueError):
        check_review(tmp_path, cable.execution.manifest)


@pytest.mark.parametrize(
    "policy",
    [
        Supervision(sample_available=lambda i: i != 21),
        Supervision(barrier=lambda seq: "veto" if seq == 20 else None),
        Supervision(barrier=lambda seq: "reconnect" if seq == 20 else None),
    ],
)
def test_second_advice_cannot_override_a_missing_sample_or_veto(policy):
    with pytest.raises(ControlError) as stopped:
        push(supervision=policy)
    s = stopped.value.execution.summary
    assert s["outcome"] == "unknown" and s["help_requests"] == 2
    assert s["writes"] == s["acknowledgements"] == 19


def test_no_successful_replacement_leaves_the_transfer_unknown(monkeypatch):
    previous = execution.rehearse

    def impossible(scope, *args, **kwargs):
        if scope["request"] == 2:
            raise InsufficientEvidence("No admissible model prediction")
        return previous(scope, *args, **kwargs)

    monkeypatch.setattr(execution, "rehearse", impossible)
    with pytest.raises(InsufficientEvidence, match="No admissible") as stopped:
        push()
    summary = stopped.value.execution.summary
    assert summary["outcome"] == "unknown" and summary["cause"] == "revoked"
    assert summary["writes"] == summary["acknowledgements"] == 19
