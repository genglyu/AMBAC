"""Recover action from sensor data only, then compare it with separately logged acts."""

import json
from copy import deepcopy

import numpy as np
import pytest

from ambac.twin import ROOT
from ambac.twin.control.adaptive import execution
from ambac.twin.control.adaptive.experience import practice
from ambac.twin.control.adaptive.reconstruction import derive, load_channels, measurements
from ambac.twin.control.gate import ControlError, series_digest
from ambac.twin.controller import adapt
from scripts.study.adaptive_reconstruction import check_commands


def example(name):
    return json.loads((ROOT / "examples/weftlark" / (name + ".json")).read_text())


@pytest.fixture(scope="module")
def cable():
    job = example("force")
    scene = example("rest.scene")
    memory = None
    for mass in (6000.0, 6500.0):
        scene["attachment"]["mass_kg"] = mass
        memory = practice(memory, adapt(job, scene))
    result = adapt(job, example("rest.scene"), memory=memory, noise=example("noisy"), seed=1482)
    assert result.report["forecasts"] < 6
    return job, memory, result


def test_reconstruct_without_plant_journal_advice_or_logged_prior(cable, tmp_path, monkeypatch):
    job, memory, result = cable
    raw = measurements(result.observations, result.feedback)
    for label in (
        "prior",
        "missing",
        "strategy",
        "estimated",
        "load_review",
        "velocity",
        "accel_error",
        "change_Nm",
        "mass_kg",
    ):
        assert label not in json.dumps(raw)
    sensor_log = tmp_path / "channels"
    sensor_log.mkdir()
    survey = {k: v for k, v in raw.items() if k != "feedback"}
    for name, data in [
        ("request", job),
        ("observations", survey),
        ("feedback", raw["feedback"]),
    ]:
        (sensor_log / f"{name}.json").write_text(json.dumps(data))

    def forbidden(*args, **kwargs):
        raise AssertionError("Offline reconstruction crossed the measurement boundary")

    monkeypatch.setattr(execution, "scene_body", forbidden)
    monkeypatch.setattr(execution, "AdaptiveSession", forbidden)
    monkeypatch.setattr(execution, "rehearse", forbidden)
    monkeypatch.setattr(execution, "Instruments", forbidden)
    monkeypatch.setenv("WEFTLARK_REPLAY", str(tmp_path / "missing-program"))
    reconstructed = derive(*load_channels(sensor_log), memory=memory)
    assert reconstructed.selected == result.report["selected"]
    assert reconstructed.reviews == result.report["load_reviews"]
    for k in ("estimated_qpos", "estimated_qvel", "accel_error_m_s2"):
        np.testing.assert_array_equal(reconstructed.arrays[k], [r[k] for r in result.feedback])
    times = reconstructed.arrays["at_ns"]
    np.testing.assert_array_equal(times[:7], np.array([0, 40, 80, 120, 160, 200, 280]) * 1_000_000)
    for row in result.plan["predictions"]:
        assert reconstructed.predictions[row["candidate"]]["series_sha256"] == row["series_sha256"]
    result.save(tmp_path / "reference")
    journal = tmp_path / "reference/weftlark.jsonl.gz"
    run = result.report["weftlark"]["run"]
    assert check_commands(reconstructed, journal, run) == result.report["weftlark"]["writes"]
    reconstructed.arrays["tau_Nm"][0, 0] += 1e-8
    with pytest.raises(ValueError, match="Different nominal-slot torque"):
        check_commands(reconstructed, journal, run)


def test_saved_estimates_and_torques_have_no_influence(cable):
    job, memory, result = cable
    observations, feedback = deepcopy((result.observations, result.feedback))
    observations["prior"] = dict(part="not_a_link", missing=["bad"])
    for pulse in observations["pulses"]:
        pulse["change_Nm"] = [1e12]
        pulse["picture"] = None
    for row in feedback:
        row.update(estimated_qpos=[200], estimated_qvel=[], accel_error_m_s2=1234, load_review={})
    raw = measurements(observations, feedback)
    assert raw == measurements(result.observations, result.feedback)
    rebuilt = derive(job, raw, memory=memory)
    assert rebuilt.report()["series_sha256"] == series_digest(rebuilt.arrays)
    old = [
        r["data"]["tau_Nm"] for r in result.execution.events if r["packet"]["event"]["op"] == "propose"
    ]
    np.testing.assert_array_equal(rebuilt.arrays["tau_Nm"], old)


@pytest.mark.parametrize(
    "kind", ["timestamp", "missing", "acceleration", "unseen", "stale", "calibration", "hidden"]
)
def test_lost_or_inconsistent_evidence_cannot_produce_a_full_trace(cable, kind):
    job, memory, result = cable
    raw = deepcopy(measurements(result.observations, result.feedback))
    batch = raw["feedback"][1]
    if kind == "timestamp":
        batch["frames"][1]["time_s"] = batch["frames"][0]["time_s"]
    elif kind == "missing":
        raw["feedback"].pop()
    elif kind == "acceleration":
        batch["accel_m_s2"][2] += 0.5
    elif kind == "unseen":
        batch["frames"][1]["object_m"] = None
    elif kind == "stale":
        raw["pulses"][-1]["samples"][3] = raw["pulses"][-1]["samples"][2]
    elif kind == "calibration":
        raw["vehicle"] = "zaku"
    else:
        raw["scene"] = example("rest.scene")
    with pytest.raises((ValueError, ControlError)):
        derive(job, raw, memory=memory)


@pytest.mark.parametrize(
    "scene,job,options",
    [
        ("rigid.scene", "adapt", dict(reference=True)),
        ("rest.scene", "force", dict(fixed_probes=True)),
        ("push.scene", "force", dict(step=0.0025)),
    ],
)
def test_ablation_or_half_step_requires_no_assessment(scene, job, options):
    request = example(job)
    result = adapt(request, example(scene), **options)
    rebuilt = derive(
        request,
        measurements(result.observations, result.feedback),
        **{k: v for k, v in options.items() if k != "step"},
    )
    old = [
        r["data"]["tau_Nm"] for r in result.execution.events if r["packet"]["event"]["op"] == "propose"
    ]
    np.testing.assert_array_equal(rebuilt.arrays["tau_Nm"], old)
    assert len(rebuilt.predictions) == 6
    assert rebuilt.selected == result.report["selected"]
