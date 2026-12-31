"""Blind simulation, active observation, stale experience and independent assessment."""

import json
from copy import deepcopy

import numpy as np
import pytest

from ambac.twin import ROOT
from ambac.twin.control.adaptive.audit import evaluate
from ambac.twin.control.adaptive.body import PERIOD, STEP, scene_body
from ambac.twin.control.adaptive.execution import parse
from ambac.twin.control.adaptive.experience import practice
from ambac.twin.control.adaptive.identify import NPROBE, InsufficientEvidence, reconstruct
from ambac.twin.control.gate import ControlError, digest, replay
from ambac.twin.control.records import check_review, verify
from ambac.twin.control.session import Supervision
from ambac.twin.controller import adapt


def example(name):
    return json.loads((ROOT / "examples/weftlark" / (name + ".json")).read_text())


@pytest.fixture(scope="module")
def rigid():
    return adapt(example("adapt"), example("rigid.scene"))


def events(result, op):
    return [r["packet"]["event"] for r in result.execution.events if r["packet"]["event"]["op"] == op]


def test_probe_reconstruction_without_scene_or_velocity(rigid):
    r = rigid.report
    e = r["estimate"]
    measurements = rigid.observations
    assert set(measurements) == {"vehicle", "noise", "prior", "pulses", "frames"}
    assert len(measurements["pulses"]) == 6 and len(measurements["frames"]) == 49
    assert "velocity" not in json.dumps(measurements)
    assert all(
        key not in json.dumps(measurements) for key in ("missing", "mass_kg", "fraction", "payload")
    )
    assert e["missing"] == ["left_arm"] and e["part"] == "hull"
    assert e["loss_fraction"] == pytest.approx(0.073, abs=1.0e-6)
    assert e["payload_kg"] == pytest.approx(6314.0, abs=1.0e-3)
    assert e["interaction"] == "rigid"
    assert e["held_out_accel_m_s2"] < e["threshold_m_s2"]
    np.testing.assert_allclose(e["system_com_world_m"], rigid.series["com"][48], atol=1e-7)
    other = reconstruct(json.loads(json.dumps(measurements))).record
    assert {k for k in e if e[k] != other[k]} <= {"fit_ms"}
    modified = deepcopy(measurements)
    modified["pulses"][-1]["accel_after_m_s2"][0] += 0.01
    with pytest.raises(InsufficientEvidence, match="Held-out"):
        reconstruct(modified)
    modified = deepcopy(measurements)
    modified["frames"].pop(3)
    with pytest.raises(InsufficientEvidence, match="Missing optical"):
        reconstruct(modified)


def test_ask_reobserve_final_write_and_coast(rigid, tmp_path):
    s = rigid.report["weftlark"]
    assert s["outcome"] == "success" and s["physical_outcome"] == "unknown"
    assert s["writes"] == s["acknowledgements"] == len(events(rigid, "commit"))
    assert s["help_requests"] == 1
    assert len(events(rigid, "propose")) == s["writes"]
    assert events(rigid, "advise")[0]["hint"] == rigid.plan["selected"]
    advised = int(events(rigid, "advise")[0]["at_ns"])
    resume = events(rigid, "resume")[0]
    sensor = events(rigid, "observe")[resume["sample"] - 1]
    mid, half = int(sensor["sampled_ns"]), int(sensor["error_ns"])
    assert advised == 240_000_000
    assert advised < mid - half == 245_000_000
    assert mid + half == int(sensor["at_ns"]) == 280_000_000
    for observation, feedback in zip(
        events(rigid, "observe")[resume["sample"] - 1 :], rigid.feedback[:-1], strict=True
    ):
        stamp, error = int(observation["sampled_ns"]), int(observation["error_ns"])
        assert stamp - error == round(feedback["frames"][0]["time_s"] * 1e9)
        assert stamp + error == round(feedback["frames"][-1]["time_s"] * 1e9)
    assert not rigid.series["tau"][48:56].any()
    assert not rigid.series["tau"][-401:].any()
    assert s["assessment"]["metrics"]["coast_samples"] == 401
    rigid.save(tmp_path)
    assert replay(tmp_path) == s
    file = tmp_path / "forecast.json"
    data = json.loads(file.read_text())
    data["predictions"][0]["cost"] = 0
    file.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="Mismatched model branch"):
        check_review(tmp_path, rigid.execution.manifest)
    with pytest.raises(ValueError, match="Mismatched artifact"):
        replay(tmp_path)


@pytest.mark.parametrize("name,kind,sign", [("tow", "cable", 1), ("push", "push", -1)])
def test_pull_and_push_start_at_same_distance(name, kind, sign):
    job = example("force")
    scene = example(name + ".scene")
    result = adapt(job, scene)
    report = result.report
    est = report["estimate"]
    assert np.isclose(result.series["distance_m"][0], 3.0)
    assert report["weftlark"]["outcome"] == "success"
    assert est["interaction"] == kind and sign * est["initial_force_N"] > 0
    assert est["payload_kg"] == pytest.approx(6314.0, abs=0.2)
    assert est["stiffness_N_m"] == pytest.approx(3465.0, abs=1)
    assert est["neutral_length_m"] == pytest.approx(scene["attachment"]["length_m"], abs=1e-4)
    m = report["weftlark"]["assessment"]["metrics"]
    assert m["active_rate_deg_s"] <= 0.05 and m["force_error_N"] < 5.0
    assert m["signed_object_delta_v_m_s"] > 0 and "coast_samples" not in m
    key, initial, target, force = parse(job)
    z = {k: a.copy() for k, a in result.series.items()}
    z["force_N"][-5] = 0.0
    f = evaluate(
        scene_body(key, initial, scene), z, target, m["cutoff_s"], step=STEP, kind=kind, force_goal=force
    )
    assert {"history.engaged", "target.load"} <= set(f.failed)


def test_refinement_keeps_same_camera_and_normalized_readings():
    job = example("force")
    scene = example("tow.scene")
    noise = example("sensors")
    base, half = [adapt(job, scene, step=h, noise=noise, seed=1482) for h in (STEP, STEP / 2)]
    assert len(base.observations["frames"]) == len(half.observations["frames"]) == 49
    assert len(half.series["t"]) == 2 * len(base.series["t"]) - 1
    for result in (base, half):
        assert result.report["weftlark"]["outcome"] == "success"
        assert abs(result.report["estimate"]["payload_kg"] - 6314) < 0.05 * 6314
    assert base.report["selected"] == half.report["selected"]


def test_old_mass_is_not_a_measurement_or_authority(rigid):
    memory = practice(None, rigid)
    with pytest.raises(ValueError, match="Repeated"):
        practice(memory, rigid)
    scene = example("rigid.scene")
    scene["attachment"]["mass_kg"] = 5200
    second = adapt(example("adapt"), scene, memory=memory)
    memory = practice(memory, second)
    scene["attachment"]["mass_kg"] = 5857
    warm = adapt(example("adapt"), scene, memory=memory)
    assert warm.report["estimate"]["payload_kg"] == pytest.approx(5857, abs=0.01)
    assert warm.report["forecasts"] == 1 and warm.report["estimate"]["prior_accepted"]
    assert warm.report["weftlark"]["run"] != rigid.report["weftlark"]["run"]
    assert warm.execution.manifest["simulation_preflight"]["release"]["parent"] == digest(
        rigid.execution.manifest["simulation_preflight"]["release"]
    )
    other = adapt(example("adapt"), {"loss": {"body": "shin_l", "fraction": 0.5}}, memory=memory)
    assert not other.report["estimate"]["prior_accepted"] and other.report["forecasts"] == 6
    assert other.report["estimate"]["part"] == "shin_l"
    memory["entries"][0]["strategy"] = "tampered"
    with pytest.raises(ValueError, match="Incompatible"):
        adapt(example("adapt"), scene, memory=memory)


def test_nominal_inertia_can_reach_the_angle_and_still_drift():
    scene = example("rigid.scene")
    result = adapt(example("adapt"), scene, reference=True)
    s = result.report["weftlark"]
    assert s["outcome"] == "failure"
    assert "constraints.joint_drift_deg" in s["assessment"]["failed"]
    with pytest.raises(ValueError, match="successful"):
        practice(None, result)


@pytest.mark.parametrize(
    "channels", [["elbow_l"], ["shoulder_pitch_l", "shoulder_out_l", "shoulder_twist_l", "elbow_l"]]
)
def test_unobserved_intact_link_is_not_a_detachment(channels):
    with pytest.raises(InsufficientEvidence, match="Unobserved joints|surviving joint") as error:
        adapt(example("adapt"), {}, occluded=channels)
    s = error.value.execution.summary
    assert s["writes"] == s["acknowledgements"] == NPROBE
    assert s["help_requests"] == 1 and s["outcome"] == "unknown"


@pytest.mark.parametrize("marker", ["tip", "object"])
def test_external_force_without_a_track_is_unresolved(marker):
    with pytest.raises(InsufficientEvidence, match="no tracked object|No contact marker"):
        adapt(example("adapt"), example("tow.scene"), occluded=[marker])


@pytest.mark.parametrize("case", ["slack", "unexcited", "noisy", "too_far", "no_force"])
def test_refuse_unresolved_or_infeasible_contact(case):
    job = example("adapt")
    scene = example("tow.scene")
    noise = {}
    if case == "slack":
        scene["attachment"].update(extension_m=-0.4, speed_m_s=0)
    elif case == "unexcited":
        scene["attachment"].update(extension_m=0.0, speed_m_s=0)
    elif case == "noisy":
        noise = {"accel_m_s2": 1.0}
    elif case == "too_far":
        job["goal"]["relative_rotvec_deg"] = [120, 0, 0]
    else:
        job = example("force")
        scene = {}
    with pytest.raises(InsufficientEvidence) as error:
        adapt(job, scene, noise=noise)
    s = error.value.execution.summary
    assert s["writes"] == s["acknowledgements"] == NPROBE and s["cause"] == "revoked"
    assert not any(row["packet"]["event"]["op"] == "advise" for row in error.value.execution.events)


def test_fresh_observation_and_final_barrier_after_advice():
    for policy in (
        Supervision(sample_available=lambda tick: tick != NPROBE + 1),
        Supervision(barrier=lambda seq: "reconnect" if seq == NPROBE + 1 else None),
    ):
        with pytest.raises(ControlError) as error:
            adapt(example("force"), example("push.scene"), supervision=policy)
        s = error.value.execution.summary
        assert s["outcome"] == "unknown" and s["writes"] == s["acknowledgements"] == NPROBE


def test_forecast_scope_and_expiry_are_checked(rigid):
    packet = deepcopy(rigid.plan["packets"][0])
    assert packet["query"]["issued_ns"] == str(int(NPROBE * PERIOD * 1e9))
    with pytest.raises(ControlError, match="obsolete_forecast"):
        verify("forecast", packet | {"current": None})
    with pytest.raises(ControlError, match="expired_forecast"):
        verify("forecast", packet | {"now_ns": packet["query"]["until_ns"]})
    record = deepcopy(rigid.execution.manifest["simulation_preflight"])
    record["installed"]["model"] = "a" * 64
    with pytest.raises(ControlError, match="artifact_mismatch"):
        verify("lock", record)


def test_request_has_no_place_for_hidden_damage_or_mass():
    for extra in ({"loss": 1}, {"limbs": {"left_arm": "missing"}}, {"mass_kg": 6000}):
        job = example("adapt")
        job["state"].update(extra)
        with pytest.raises(ValueError, match="unknown"):
            adapt(job, {})


def test_large_loss_falls_back_beyond_first_order_ranking():
    scene = dict(limbs={"left_arm": "missing"}, loss={"body": "shin_l", "fraction": 0.54474248223})
    result = adapt(example("adapt"), scene)
    e = result.report["estimate"]
    assert e["part"] == "shin_l" and e["loss_fraction"] == pytest.approx(0.54474248223, abs=1e-6)
    assert result.report["weftlark"]["outcome"] == "success"


def test_close_scores_keep_an_energy_comparison():
    from scripts.study.adaptive_control import cases

    # The prior and its energy alternative must both be simulated.
    # Their relative score depends on the inertias of the installation.
    selected = cases(20261229, 4, 12)
    memory = None
    for i in (5, 7):
        trial = selected["practice"][i]
        memory = practice(memory, adapt(trial["job"], trial["scene"]))
    case = selected["holdout"][23]
    result = adapt(case["job"], case["scene"], memory=memory, noise=case["noise"], seed=case["seed"])
    r = result.report
    trials = result.plan["predictions"]
    assert r["forecasts"] == len(trials) == 2
    assert trials[0]["candidate"] == r["suggested"] == "motion.24.45"
    assert trials[1]["candidate"] == "energy.24.45"
    assert all(t["outcome"] == "success" for t in trials)
    assert 0 < abs(trials[0]["cost"] - trials[1]["cost"]) < 0.01
    assert r["selected"] == min(trials, key=lambda t: t["cost"])["candidate"]
    assert r["weftlark"]["outcome"] == "success"
    assert r["weftlark"]["assessment"]["metrics"]["positive_work_J"] == pytest.approx(1686.74, abs=0.1)


@pytest.mark.parametrize("index", [80, 134])
def test_angular_noise_must_not_leave_moving_joints_at_cutoff(index):
    from scripts.study.adaptive_observations import crossed

    # Two independent 10x-noise regressions. A fully weighted servo caused
    # both excessive pointing error and motion during the unpowered coast.
    c = list(crossed(20261231, 8))[index]
    result = adapt(c["job"], c["scene"], seed=c["seed"], noise=c["noise"])
    s = result.report["weftlark"]
    assert s["outcome"] == "success"
    assert s["assessment"]["metrics"]["joint_drift_deg"] < 0.001
    assert s["assessment"]["metrics"]["target_error_deg"] < 0.001
    assert s["assessment"]["metrics"]["coast_samples"] == 401


def test_only_free_body_settling_transfers_to_joint_damping():
    from ambac.twin.control.adaptive.body import Sample
    from ambac.twin.control.adaptive.policy import Feedback, repertoire

    vehicle, angle, goal, _ = parse(example("adapt"))
    for name in ("push", "rigid", "tow"):
        body = scene_body(vehicle, angle, example(name + ".scene"))
        for strategy in repertoire(body.fixture.contact):
            servo = Feedback(body, Sample.read(body.d), goal, strategy)
            weights = np.array([servo.attitude_weight(i) for i in range(strategy.ticks)])
            assert np.all(weights[: strategy.slew_ticks] == 1.0)
            if body.fixture.contact:
                assert np.all(weights == 1)
            else:
                assert np.all(weights[-10:] == 0)
                assert np.all(np.diff(weights) <= 0)
                assert weights[-25] == 1.0 and 0.0 < weights[-15] < 1.0


def test_a_stale_free_model_cannot_switch_off_contact_feedback():
    from ambac.twin.control.adaptive.body import Sample
    from ambac.twin.control.adaptive.policy import Feedback, repertoire

    vehicle, angle, goal, _ = parse(example("adapt"))
    nominal = scene_body(vehicle, angle, {})
    strategy = next(repertoire(contact=True))
    nominal_servo = Feedback(nominal, Sample.read(nominal.d), goal, strategy)
    assert all(nominal_servo.attitude_weight(i) == 1 for i in range(strategy.ticks))
