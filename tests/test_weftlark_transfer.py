"""Blind transfer, causal recalibration and weak-excitation counterexamples."""

import json
from copy import deepcopy

import numpy as np
import pytest

from ambac.twin import ROOT
from ambac.twin.control.adaptive.experience import practice
from ambac.twin.control.adaptive.identify import InsufficientEvidence, reconstruct
from ambac.twin.control.adaptive.load_track import UPDATES, MomentumObserver, recheck
from ambac.twin.control.adaptive.sensors import Picture
from ambac.twin.control.gate import ControlError
from ambac.twin.control.session import Supervision
from ambac.twin.controller import adapt
from scripts.study.adaptive_observations import crossed
from scripts.study.contact_observations import conditions


def example(name):
    return json.loads((ROOT / "examples/weftlark" / (name + ".json")).read_text())


def run(case):
    return adapt(case["job"], case["scene"], noise=case["noise"], seed=case["seed"])


@pytest.fixture(scope="module")
def stationary():
    return adapt(example("force"), example("rest.scene"), noise=example("noisy"), seed=1482)


def test_contradictory_optical_displacement_stays_unknown():
    case = list(crossed(20270101, 8))[140]
    with pytest.raises(InsufficientEvidence, match="optical displacement") as stopped:
        run(case)
    assert stopped.value.execution.summary["outcome"] == "unknown"


@pytest.mark.parametrize("index", [98, 101])
def test_rigid_offset_and_joint_travel_separate_inertias(index):
    # Same attachment, once with each arm condition. Scale sensor noise
    # until the initial mass estimate is wrong by at least one fifth.
    case = list(crossed(20270101, 8))[index]
    case["noise"] = {k: 2.5 * v for k, v in case["noise"].items()}
    result = run(case)
    e = result.report["estimate"]
    truth = case["scene"]["attachment"]["mass_kg"]
    assert abs(e["preliminary_payload_kg"] / truth - 1) > 0.20
    assert abs(e["payload_kg"] / truth - 1) < 0.005
    assert e["joint_fit_frames"] == 41 and e["joint_check_frames"] == 8
    assert result.report["weftlark"]["outcome"] == "success"
    assert result.report["weftlark"]["assessment"]["metrics"]["joint_drift_deg"] < 0.001
    assert recheck(result.observations, result.feedback) == []
    modified = deepcopy(result.observations)
    modified["frames"][-1]["angle_rad"][-1] += 0.02
    with pytest.raises(InsufficientEvidence, match="optical displacement"):
        reconstruct(modified)


def test_accurate_attachment_fit_is_not_physical_success():
    case = list(crossed(20270101, 8))[101]
    case["noise"] = {k: 4 * v for k, v in case["noise"].items()}
    r = run(case).report
    assert abs(r["estimate"]["payload_kg"] / case["scene"]["attachment"]["mass_kg"] - 1) < 0.005
    assert r["weftlark"]["assessment"]["metrics"]["joint_drift_deg"] > 0.001
    assert r["weftlark"]["outcome"] == "failure"


def test_new_probe_direction_uses_two_past_intervals_and_preserves_impulse(stationary):
    fixed = adapt(
        example("force"), example("rest.scene"), noise=example("noisy"), seed=1482, fixed_probes=True
    )
    assert fixed.observations["pulses"][:2] == stationary.observations["pulses"][:2]
    assert fixed.observations["frames"][:17] == stationary.observations["frames"][:17]
    assert (
        fixed.observations["pulses"][2]["change_Nm"] != stationary.observations["pulses"][2]["change_Nm"]
    )
    for trial in (stationary, fixed):
        readings = trial.observations["pulses"]
        commands = np.cumsum([p["change_Nm"] for p in readings], axis=0)
        np.testing.assert_allclose(commands.sum(axis=0), 0, atol=1e-7)
        assert [len(p["samples"]) for p in readings] == [7] * 6
        estimate = trial.report["estimate"]
        assert estimate["load_fit_samples"] == 40 and estimate["load_check_samples"] == 8
        assert np.linalg.norm(estimate["initial_velocity_m_s"]) < 0.005
        assert trial.report["weftlark"]["outcome"] == "success"
    with pytest.raises(ValueError, match="successful adaptive"):
        practice(None, fixed)


def test_feedback_uses_new_optical_observations_and_preserves_original_forecast(stationary):
    report = stationary.report
    original = report["estimate"]
    assert stationary.plan["snapshot"]["estimate"]["payload_kg"] == original["payload_kg"]
    checks = report["load_reviews"]
    assert [r["t_s"] for r in checks] == pytest.approx(UPDATES)
    assert [r["fit_frames"] for r in checks] == [153, 185, 233]
    assert all(r["check_frames"] == 8 and r["updated"] for r in checks)
    assert all(r["contact"]["updated"] for r in checks)
    assert checks[0]["previous_kg"] == original["payload_kg"]
    assert abs(checks[-1]["payload_kg"] - 6314) < abs(original["payload_kg"] - 6314) / 4
    assert practice(None, stationary)["entries"][0]["payload_kg"] == checks[-1]["payload_kg"]
    channel = [{"frames": row["frames"]} for row in stationary.feedback]
    assert recheck(stationary.observations, channel) == checks
    # Later observations have no effect on the first decision.
    early = deepcopy(channel)
    early[-1]["frames"][-1]["object_m"][0] += 0.05
    assert recheck(stationary.observations, early) == checks


@pytest.mark.parametrize("index", [344, 347])
def test_recover_load_with_and_without_arm_loss(index):
    case = list(crossed(20270103, 12))[index]
    truth = case["scene"]["attachment"]["mass_kg"]
    report = run(case).report
    assert report["weftlark"]["outcome"] == "success"
    assert abs(report["estimate"]["payload_kg"] / truth - 1) > 0.07
    assert abs(report["load_reviews"][-1]["payload_kg"] / truth - 1) < 0.01
    assert report["weftlark"]["assessment"]["metrics"]["force_error_N"] < 25


@pytest.mark.parametrize("fault", ["time", "missing", "empty", "held", "marker", "noise"])
def test_invalid_or_missing_sensor_evidence(stationary, fault):
    sensor = deepcopy(stationary.observations)
    pulses = sensor["pulses"]
    if fault == "time":
        pulses[-1]["samples"][4]["time_s"] = pulses[-1]["samples"][3]["time_s"]
    elif fault == "missing":
        del pulses[-1]["samples"]
    elif fault == "empty":
        for pulse in pulses:
            pulse["samples"].clear()
    elif fault == "held":
        pulses[-1]["samples"][-1]["accel_m_s2"][0] += 0.05
    elif fault == "marker":
        sensor["frames"][-1]["object_m"].pop()
    else:
        sensor["noise"]["angle_rad"] = -1.0
    with pytest.raises(ValueError if fault == "noise" else InsufficientEvidence):
        reconstruct(sensor)


@pytest.mark.parametrize("fault", ["duplicate", "missing", "nan", "late", "marker"])
def test_missing_transfer_evidence(stationary, fault):
    feedback = deepcopy(stationary.feedback)
    first = feedback[0]["frames"]
    if fault == "duplicate":
        first[1] = first[0]
    elif fault == "missing":
        first.pop()
    elif fault == "nan":
        first[0]["time_s"] = float("nan")
    elif fault == "late":
        feedback = feedback[:12]
    else:
        first[0]["tip_m"] = None
    with pytest.raises(InsufficientEvidence):
        recheck(stationary.observations, feedback)


def test_mass_review_checks_an_unused_interval_before_a_local_change(stationary):
    sensor = stationary.observations
    observer = MomentumObserver(reconstruct(sensor), sensor["noise"])
    observer.append([Picture.restore(p) for p in sensor["frames"]])
    for group in deepcopy(stationary.feedback):
        if group["t_s"] + 1e-9 >= UPDATES[0]:
            group["frames"][-1]["base_m"][0] += 0.1
        row = observer.append([Picture.restore(p) for p in group["frames"]])
        if row:
            break
    assert row["reason"] == "unresolved_motion" and not row["updated"]
    assert observer.current == observer.prior


def test_out_of_scope_recalibration_revokes_before_next_write(monkeypatch):
    original = MomentumObserver.check

    def changed(self):
        self.prior *= 0.5
        return original(self)

    monkeypatch.setattr(MomentumObserver, "check", changed)
    with pytest.raises(InsufficientEvidence, match="reviewed envelope") as exc:
        adapt(example("force"), example("rest.scene"), noise=example("noisy"), seed=1482)
    s = exc.value.execution.summary
    assert s["cause"] == "revoked" and s["outcome"] == "unknown" and s["help_requests"] == 2
    assert s["writes"] == s["acknowledgements"] == 19


def test_platform_still_owns_final_write_after_a_review():
    with pytest.raises(ControlError) as exc:
        adapt(
            example("force"),
            example("rest.scene"),
            supervision=Supervision(barrier=lambda seq: "reconnect" if seq == 20 else None),
        )
    s = exc.value.execution.summary
    assert s["outcome"] == "unknown" and s["physical_outcome"] == "unknown"
    assert s["writes"] == s["acknowledgements"] == 19


def test_weak_transfer_design_has_no_imposed_radial_motion():
    grid = list(conditions(20270112, 8))
    assert len(grid) == 192 and len({c["group"] for c in grid}) == 64
    for case in grid:
        obj = case["scene"]["attachment"]
        assert abs(np.dot(obj["velocity_m_s"], obj["direction"])) < 1e-10
        assert (
            np.linalg.norm(obj["velocity_m_s"]) > 0
            if case["motion"] == "transverse"
            else not any(obj["velocity_m_s"])
        )
    scene = example("rest.scene")
    scene["attachment"]["speed_m_s"] = 0.5
    with pytest.raises(ValueError, match="either"):
        adapt(example("force"), scene)
