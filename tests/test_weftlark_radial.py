"""Only variation excited by the measured approach is available to the solver."""

import json

import numpy as np
import pytest

from ambac.twin import ROOT
from ambac.twin.control.adaptive import execution
from ambac.twin.control.adaptive.adviser import Adviser
from ambac.twin.control.adaptive.reconstruction import derive, measurements
from ambac.twin.controller import adapt
from scripts.study.moving_probe import examples


def sample(name):
    return json.loads((ROOT / f"examples/weftlark/{name}.json").read_text())


@pytest.fixture(scope="module", params=["observe", "vary", "generate"])
def diagnosis(request, adviser_files):
    mode = request.param
    gen = mode == "generate"
    model = Adviser.read(adviser_files / "generate.npz") if gen else None
    job = sample("radial")
    opts = dict(probe_profile="vary" if gen else mode, adviser=model)
    trial = adapt(job, sample("radial.scene"), seed=2025366217, noise=sample("sensors"), **opts)
    return trial, job, opts


def test_change_speed_or_listen_longer(diagnosis):
    trial, _, opts = diagnosis
    response = trial.report
    assert response["weftlark"]["outcome"] == "success"
    assert response["probe_profile"] == opts["probe_profile"]
    selected = response["excitation"]
    assert selected["check_speed"]
    extra = selected["precision"]
    if opts["probe_profile"] == "observe":
        assert extra["extra_ticks"] == 2
        assert extra["parameter"] == "confounded_stiffness"
        assert extra["relative_sigma"] > 0.2
        assert "pulse_accel_m_s2" not in selected
    else:
        assert extra["extra_ticks"] == 0
        assert extra["relative_sigma"] <= 0.2
        assert 0 < abs(selected["pulse_accel_m_s2"]) <= 2.0
        assert sum(selected["shape"]) == 0
        assert abs(response["estimate"]["stiffness_N_m"] / 2607 - 1) < 0.2
    p = trial.observations["pulses"]
    assert len(p) == 6 + extra["extra_ticks"]
    torque = np.cumsum([x["change_Nm"] for x in p], axis=0)
    np.testing.assert_allclose(torque.sum(0), 0.0, atol=1e-7)
    if len(p) > 6:
        np.testing.assert_allclose(torque[6:], 0.0, atol=1e-7)


def test_rebuild_both_advisers_without_hidden_attachment(diagnosis, monkeypatch):
    trial, job, opts = diagnosis
    raw = measurements(trial.observations, trial.feedback)

    def forbidden(*args, **kwargs):
        raise AssertionError("Attempted to read the simulator")

    monkeypatch.setattr(execution, "scene_body", forbidden)
    monkeypatch.setattr(execution, "AdaptiveSession", forbidden)
    result = derive(job, raw, **opts)
    assert result.excitation == trial.report["excitation"]
    old = [
        e["data"]["tau_Nm"] for e in trial.execution.events if e["packet"]["event"]["op"] == "propose"
    ]
    np.testing.assert_array_equal(result.arrays["tau_Nm"], old)
    assert result.selected == trial.report["selected"]


@pytest.mark.parametrize(
    "profile,fixed", [("moving", False), (False, False), ("vary", True), ("observe", True)]
)
def test_unknown_or_competing_probe_never_starts(profile, fixed, monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("Invalid configuration reached simulation")

    monkeypatch.setattr(execution, "scene_body", forbidden)
    with pytest.raises(ValueError, match="probe profile"):
        adapt(sample("radial"), sample("radial.scene"), probe_profile=profile, fixed_probes=fixed)


def test_fresh_scenarios_and_repeated_noise_have_distinct_denominators():
    repeated = list(examples("exception", 64, 20271014))
    assert len({r["group"] for r in repeated}) == 1
    assert len({r["seed"] for r in repeated}) == len(repeated) == 65
    assert repeated[0]["scene"] == sample("radial.scene")
    assert repeated[0]["job"] == sample("radial")
    assert repeated[0]["noise"] == sample("sensors")
    new = list(examples("other", 16, 20271018))
    assert len({r["group"] for r in new}) == len(new) == 32
    assert {r["motion"] for r in new} == {"rest", "transverse"}
    for r in new:
        obj = r["scene"]["attachment"]
        assert abs(np.dot(obj["direction"], obj["velocity_m_s"])) < 1e-10
        assert bool(np.linalg.norm(obj["velocity_m_s"])) == (r["motion"] == "transverse")
