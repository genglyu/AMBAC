"""Unknown rate-dependent forces, native contact checks and blind reconstruction."""

import json
from copy import deepcopy

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from ambac.twin import ROOT
from ambac.twin.control.adaptive.body import scene_body
from ambac.twin.control.adaptive.compliance import load_law, rates
from ambac.twin.control.adaptive.identify import InsufficientEvidence, reconstruct
from ambac.twin.control.adaptive.load_track import recheck
from ambac.twin.control.adaptive.reconstruction import derive, measurements
from ambac.twin.controller import adapt
from scripts.study.damped_contact import cases


def example(name):
    return json.loads((ROOT / "examples/weftlark" / (name + ".json")).read_text())


def scene(kind):
    data = example("damped.scene")
    if kind == "push":
        data["attachment"].update(kind=kind, extension_m=-0.3, length_m=3.3)
    return data


@pytest.mark.parametrize("kind", ["cable", "push"])
def test_loaded_force_law_matches_engine_on_both_speed_branches(kind):
    body = scene_body("rx78", Rotation.identity(), scene(kind))
    f, d = body.fixture, body.d
    tip = d.site("line_origin").xpos.copy()
    u = np.array([-0.8, 0.0, 0.6])
    for distance in (0.01, 0.3, 0.5):
        gap = distance if kind == "cable" else -distance
        d.qpos[-7:-4] = tip + (f.length_m + gap) * u
        for speed in (-3, -0.35, 0, 0.3, 2):
            d.qvel[-6:-3] = u * speed
            body.forward()
            predicted = load_law(gap * f.stiffness_N_m, speed, f.damping_Ns_m, cable=kind == "cable")
            np.testing.assert_allclose(-d.qfrc_passive[-6:-3], u * predicted, rtol=0, atol=1e-8)


@pytest.mark.parametrize("kind", ["push", "cable"])
def test_infer_drag_from_measurements_with_independent_step(kind):
    result = adapt(example("force"), scene(kind), step=0.0025)
    report = result.report
    assert report["weftlark"]["outcome"] == "success"
    e = report["estimate"]
    assert e["interaction"] == kind
    assert e["damping_Ns_m"] == pytest.approx(1120, rel=0.01)
    assert e["stiffness_N_m"] == pytest.approx(3465, rel=0.01)
    assert report["weftlark"]["assessment"]["metrics"]["force_error_N"] < 5.0
    last = report["load_reviews"][-1]
    assert last["payload_kg"] == pytest.approx(6314, rel=0.001)
    assert last["contact"]["damping_Ns_m"] == pytest.approx(1120, rel=0.001)
    assert (
        recheck(result.observations, [{"frames": r["frames"]} for r in result.feedback])
        == report["load_reviews"]
    )


def test_sixth_interval_is_independent_of_the_fitted_range_rate():
    length = np.linspace(3.0, 3.5, 49)
    jumps = np.array([0.5, 0.3, 1.0, -3.0, 0.8, 0.1])
    fitted = rates(length, 8, jumps)
    length[41:] += 1.0
    jumps[-1] = -400
    disturbed = rates(length, 8, jumps)
    np.testing.assert_array_equal(fitted[:41], disturbed[:41])
    assert np.linalg.norm(disturbed[41:] - fitted[41:]) > 1


def test_noise_and_nonzero_initial_motion_do_not_imply_damping():
    config = example("noisy")
    data = scene("cable")
    data["attachment"].pop("damping_Ns_m")
    result = adapt(example("force"), data, noise=config, seed=1482)
    assert result.report["estimate"]["damping_Ns_m"] == 0
    assert result.report["weftlark"]["outcome"] == "success"


def test_calibrated_probe_and_force_feedback_replay_without_hidden_damping():
    job = example("force")
    trial = adapt(job, scene("cable"), noise=example("noisy"), seed=1482)
    raw = measurements(trial.observations, trial.feedback)
    for key in ("damping_Ns_m", "stiffness_N_m", "loss_kg", "payload_kg", "change_Nm"):
        assert key not in json.dumps([job, raw])
    recovered = derive(job, raw)
    result = trial.report
    assert recovered.estimate["damping_Ns_m"] == result["estimate"]["damping_Ns_m"]
    assert recovered.reviews == result["load_reviews"]
    assert result["weftlark"]["outcome"] == "success"
    assert abs(recovered.reviews[-1]["contact"]["damping_Ns_m"] - 1120) < 30
    old = [
        row["data"]["tau_Nm"]
        for row in trial.execution.events
        if row["packet"]["event"]["op"] == "propose"
    ]
    np.testing.assert_array_equal(recovered.arrays["tau_Nm"], old)
    np.testing.assert_allclose(np.sum(old[:6], axis=0), 0, rtol=0, atol=1e-7)
    changed = deepcopy(trial.observations)
    changed["pulses"][-1]["samples"][-1]["accel_m_s2"][0] += 0.1
    with pytest.raises(InsufficientEvidence):
        reconstruct(changed)


@pytest.mark.parametrize("value", [-1, 10001, False, "1200"])
def test_out_of_range_and_non_numeric_coefficients_are_invalid(value):
    data = scene("push")
    data["attachment"]["damping_Ns_m"] = value
    with pytest.raises(ValueError):
        scene_body("rx78", Rotation.identity(), data)


def test_object_conditions_share_seed_motion_and_mission_with_elastic_control():
    trials = list(cases(20270611, 1))
    assert len(trials) == 72 and len({r["block"] for r in trials}) == 4
    for elastic, damped in zip(trials[::2], trials[1::2], strict=True):
        assert elastic["scene"]["attachment"].pop("damping_Ns_m") == 0
        assert 350 <= damped["scene"]["attachment"].pop("damping_Ns_m") <= 1850
        assert elastic["group"] != damped["group"]
        assert elastic | {"group": damped["group"]} == damped
