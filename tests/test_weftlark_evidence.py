"""Native AMBAC records, raw coast and result semantics remain independently testable."""

import json
from shutil import copyfile

import numpy as np
import pytest

from ambac.twin import ROOT
from ambac.twin.control.archive import check_pair
from ambac.twin.control.evidence import Findings, readings


@pytest.fixture(scope="module")
def ball(tmp_path_factory):
    from ambac.twin.feedback_flight import predict, rollout

    folder = tmp_path_factory.mktemp("ball")
    job = json.loads((ROOT / "examples/weftlark/ball_recovery.json").read_text())
    run = rollout(job)
    run.save(folder)
    half = predict(job, cut_at=run.report["cutoff_s"], resolution=2)
    (folder / "refined.json").write_text(json.dumps(half.report))
    return folder


@pytest.fixture
def pair(tmp_path, ball):
    for name in ("feedback.json", "refined.json", "request.json", "flight.npz", "model.json"):
        copyfile(ball / name, tmp_path / name)
    return tmp_path


def replace_json(folder, name, **changes):
    path = folder / name
    data = json.loads(path.read_text())
    data.update(**changes)
    path.write_text(json.dumps(data))


def test_ball_recovery_has_evidence_for_both_steps_but_no_device_receipt(ball):
    report = check_pair(ball)
    assert report["outcome"] == "success"
    assert report["source"] == "replay" and report["physical_outcome"] == "unknown"
    assert "writes" not in report and "acknowledgements" not in report
    assert report["request"]["state"]["vehicle"] == "ball"
    assert report["steps_s"] == [0.01, 0.005] and report["cutoff_s"] == 8.28
    assert report["metrics"]["trace.coast_samples"] == 201
    assert report["metrics"]["feedback.target_error_deg"] == pytest.approx(0.00008811542846, abs=1e-9)
    assert report["metrics"]["trace.hold_rate_deg_s"] == pytest.approx(0.00005603609928, abs=1e-9)


def test_attitude_alone_cannot_certify_a_stop(pair):
    replace_json(pair, "refined.json", hold_rate_deg_s=0.00101)
    report = check_pair(pair)
    assert report["grades"] == {"target": "pass", "constraints": "fail", "history": "pass"}
    assert report["failed"] == ["constraints.refined.hold_rate_deg_s"]
    assert report["outcome"] == "failure"


def test_unrelated_30_degree_request_cannot_claim_a_ball_recovery(pair):
    copyfile(ROOT / "examples/weftlark/turn_spline.json", pair / "request.json")
    report = check_pair(pair)
    assert report["outcome"] == "failure"
    assert {"history.feedback.request", "history.refined.request"} <= set(report["failed"])


@pytest.mark.parametrize(
    "field", ["vehicle", "installation", "catalogue_sha256", "plant_sha256", "estimate_sha256"]
)
def test_changed_model_reference_is_not_an_installed_replay(pair, field):
    replace_json(pair, "model.json", **{field: "rx78" if field == "vehicle" else "0" * 64})
    assert "history.installation" in check_pair(pair)["failed"]


@pytest.mark.parametrize("filename", ["plant.xml", "plant.mjb", "estimate.xml"])
def test_archived_model_cannot_override_the_reference(pair, filename):
    (pair / filename).write_bytes(b"old model")
    assert "history.installation" in check_pair(pair)["failed"]


@pytest.mark.parametrize("field", ["port_names", "joint_names", "mass_kg"])
def test_identical_but_incorrect_profiles_at_both_steps_are_rejected(pair, field):
    for filename in ("feedback.json", "refined.json"):
        data = json.loads((pair / filename).read_text())
        if field == "mass_kg":
            data[field] += 1
        else:
            data[field][0] = "unregistered"
        replace_json(pair, filename, **{field: data[field]})
    report = check_pair(pair)
    assert {"history.feedback.installation", "history.refined.installation"} <= set(report["failed"])


@pytest.mark.parametrize("key", ["step_s", "control_s", "cutoff_s", "passed", "rated_speed_exceeded"])
def test_native_pair_constraints_are_retained(pair, key):
    replace_json(
        pair,
        "refined.json",
        **{
            key: {
                "step_s": 0.01,
                "control_s": 0.02,
                "cutoff_s": 14.4,
                "passed": False,
                "rated_speed_exceeded": True,
            }[key]
        },
    )
    assert check_pair(pair)["outcome"] == "failure"


@pytest.mark.parametrize("name", ["flight.npz", "refined.json", "request.json", "model.json"])
def test_missing_evidence_cannot_pass(pair, name):
    (pair / name).unlink()
    report = check_pair(pair)
    assert report["outcome"] == "unknown"
    assert "history." + name in report["missing"]


def test_missing_measurement_and_known_violation_do_not_cancel(pair):
    (pair / "flight.npz").unlink()
    replace_json(pair, "refined.json", hold_speed_m_s=2e-5)
    report = check_pair(pair)
    assert report["outcome"] == "failure" and report["grades"]["history"] == "unknown"


@pytest.mark.parametrize("channel", ["tau", "u", "qvel", "energy", "H", "t", "contact_Ns"])
def test_corrupt_interior_sample_outweighs_pass_flags_and_good_endpoints(pair, channel):
    with np.load(pair / "flight.npz") as z:
        data = dict(z)
    if channel in {"tau", "u", "qvel", "H"}:
        data[channel][-100, 3 if channel == "qvel" else 0] += 0.01
    else:
        data[channel][-100] += 1.0
    np.savez(pair / "flight.npz", **data)
    assert check_pair(pair)["outcome"] == "failure"


def test_boundary_limits_are_inclusive_except_momentum():
    f = Findings()
    f.check({"target_error_deg": 0.001, "hold_rate_deg_s": 0.001, "H_error_Nms": 0.002})
    assert f.failed == ["history.H_error_Nms"]
    assert f.grades()["constraints"] == "unknown"


def test_complete_hold_has_a_continuous_clock(ball):
    with np.load(ball / "flight.npz") as z:
        data = dict(z)
    record = json.loads((ball / "feedback.json").read_text())
    data["t"] = data["t"][:-1]
    with pytest.raises(ValueError, match="Incomplete"):
        readings(data, record["request"]["goal"], record["time_s"], record["step_s"], record["mass_kg"])
