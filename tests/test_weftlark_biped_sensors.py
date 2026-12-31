"""Causal biped evidence, delayed optical fixes and original balance criteria."""

import json
from dataclasses import asdict

import mujoco as mj
import numpy as np
import pytest
from conftest import require_program

from ambac.twin import ROOT
from ambac.twin.control.biped_sensors import (
    HORIZON_NS,
    BaseObserver,
    Calibration,
    Transducers,
    instrumented_vehicle,
    reconstruct,
)
from ambac.twin.control.gate import ControlError, replay, series_digest
from ambac.twin.control.locomotion import Push, balance_skill, perform, prepare, replay_control
from ambac.twin.control.primitives import Drift
from ambac.twin.control.session import Supervision
from ambac.twin.ms_stride import vehicle
from scripts.study.locomotion_control import cases, noisy


@pytest.fixture(scope="module")
def program():
    require_program("rx78")
    return prepare("rx78", "run:2")


@pytest.fixture(scope="module")
def measured(program):
    cfg = json.loads((ROOT / "examples/weftlark/balance.json").read_text())
    assert cfg == asdict(Calibration())
    return perform(program, sensors=cfg, seed=39, blackout=(0.22, 0.02))


def test_transducers_leave_dynamics_intact_and_report_previous_acceleration(program):
    m = instrumented_vehicle("rx78", 0.0005)
    baseline = vehicle("rx78")
    for key in ("body_mass", "body_inertia", "jnt_range", "actuator_ctrlrange", "geom_size"):
        np.testing.assert_array_equal(getattr(m, key), getattr(baseline, key))
    d = mj.MjData(m)
    d.qpos[:] = program.ref["q"][0]
    d.qvel[:] = program.ref["dq"][0]
    state = dict(qpos=d.qpos.copy(), qvel=d.qvel.copy())
    cfg = noisy(0)
    ports = Transducers(m, cfg, 64, 10, None)
    observer = BaseObserver(m, state, cfg)
    previous = None
    for i in range(64):
        mj.mj_step1(m, d)
        ports.capture(i, i * 500000, d.sensordata, np.zeros(2) if i else None)
        if i:
            np.testing.assert_array_equal(ports.log["acceleration_m_s2"][i], previous)
        else:
            assert ports.log["interval_start_ns"][0] == -1
        sensed = observer.advance(i, ports.log)
        assert sensed is not d and not np.shares_memory(d.qpos, sensed.qpos)
        np.testing.assert_allclose(sensed.qpos, d.qpos, rtol=0, atol=1e-6)
        np.testing.assert_allclose(sensed.qvel, d.qvel, rtol=0, atol=2e-5)
        d.ctrl[:] = program.ref["tau"][i // 10]
        mj.mj_step2(m, d)
        previous = d.sensor("accel").data.copy()


def test_pressure_and_optical_time_are_not_renewed_by_the_servo(measured):
    events = measured.execution.events
    header = events[0]["packet"]["event"]
    assert header["profile"] == "ambac.inertial.v2"
    assert int(header["ttl_ns"]) == HORIZON_NS
    names = [i["name"] for i in header["inputs"]]
    assert "contact.current" not in names
    assert {"optical.age", "optical.used", "specific_force.x"} <= set(names)
    last, count = -1, 0
    previous_end = -1
    readings = measured.sensors
    for row in events:
        event = row["packet"]["event"]
        if event["op"] != "observe":
            continue
        mid, width = int(event["sampled_ns"]), int(event["error_ns"])
        now = int(event["at_ns"])
        latest = int(measured.series["latest_optical_ns"][count])
        assert mid > last
        assert now == mid + width == count * 500000
        assert mid - width == min(latest, max(0, now - 500000))
        assert now + 500000 < mid - width + HORIZON_NS
        data = row["data"]
        assert "contacts" not in data
        assert int(data["optical_age_ns"]) == now - latest
        if count:
            assert int(data["interval_start_ns"]) == previous_end
            assert data["acceleration_m_s2"] == readings["acceleration_m_s2"][count].tolist()
        else:
            assert data["interval_start_ns"] is None and data["acceleration_m_s2"] is None
        if data["optical_sample_ns"] is not None:
            assert latest == now - 5_000_000
            assert int(data["optical_arrived_ns"]) == now
            assert not 220_000_000 <= latest < 240_000_000
            assert int(data["optical_sample_ns"]) == latest
        last, count, previous_end = mid, count + 1, now
    assert count == 3201
    b = measured.report["balance"]
    assert b["optical_updates"] == 158
    assert b["maximum_optical_age_ms"] == pytest.approx(34.5)
    assert 0 < b["peak_com_error_m"] < 0.001
    assert 0 < b["peak_velocity_error_m_s"] < 0.01


def test_ideal_pressure_window_starts_at_previous_step(program):
    # Stop after two writes to inspect the first full pressure interval.
    with pytest.raises(ControlError) as exc:
        perform(program, supervision=Supervision(barrier=lambda i: "veto" if i == 3 else None))
    e = [x["packet"]["event"] for x in exc.value.execution.events]
    assert e[0]["ttl_ns"] == "1500000"
    samples = [x for x in e if x["op"] == "observe"]
    assert [int(x["sampled_ns"]) - int(x["error_ns"]) for x in samples] == [0, 0, 500000]


def test_rebuild_every_estimate_from_raw_channels_alone(measured, tmp_path):
    measured.save(tmp_path)
    request = json.loads((tmp_path / "request.json").read_text())
    assert "blackout" not in json.dumps(request)
    assert measured.execution.manifest["seed"] == 39
    with np.load(tmp_path / "sensors.npz", allow_pickle=False) as raw:
        assert not {"com", "qvel", "qpos", "force", "external_N"}.intersection(raw.files)
        states, actions = replay_control(request, raw)
    assert series_digest(states) == measured.report["balance"]["states_sha256"]
    for name, values in states.items():
        np.testing.assert_array_equal(values, measured.series[name])
    for name, values in actions.items():
        np.testing.assert_array_equal(values, measured.series[name])
    np.testing.assert_array_equal(actions["request"], measured.series["tau"])
    assert (
        series_digest({"request": actions["request"]}) == measured.report["balance"]["requests_sha256"]
    )
    assert not np.array_equal(states["observed_qpos"], measured.series["qpos"])
    assert not np.array_equal(states["observed_qvel"], measured.series["qvel"])
    s = replay(tmp_path)
    assert s["outcome"] == "success" and s["physical_outcome"] == "unknown"
    with (tmp_path / "sensors.npz").open("ab") as stream:
        stream.write(b"x")
    with pytest.raises(ValueError, match="Mismatched artifact"):
        replay(tmp_path)


def test_future_encoder_sample_cannot_change_earlier_torques(program, measured, monkeypatch):
    request = measured.execution.manifest["request"]
    raw = {k: a.copy() for k, a in measured.sensors.items()}
    raw["angle_rad"][61, 0] += 0.0001

    def no_integration(*args, **kwargs):
        raise AssertionError("A sensor replay cannot advance a simulation")

    for name in ("mj_step", "mj_step1", "mj_step2"):
        monkeypatch.setattr(mj, name, no_integration)
    _, actions = replay_control(request, raw, program=program)
    np.testing.assert_array_equal(actions["request"][:61], measured.series["tau"][:61])
    assert not np.array_equal(actions["request"][61], measured.series["tau"][61])


@pytest.mark.parametrize("field", ["controller_sha256", "touch_confirmation_s", "placement_gain"])
def test_command_reconstruction_binds_the_control_parameters(program, measured, field):
    request = measured.execution.manifest["request"]
    modified = request | {"options": request["options"] | {field: 42}}
    with pytest.raises(ValueError, match="Different"):
        replay_control(modified, measured.sensors, program=program)


def test_delayed_pose_has_no_effect_before_arrival(measured):
    request = measured.execution.manifest["request"]
    data = {k: a.copy() for k, a in measured.sensors.items()}
    data["optical_pose"][10, 0] += 0.01
    positions = reconstruct(request, data)["observed_qpos"]
    original = measured.series["observed_qpos"]
    np.testing.assert_array_equal(positions[:10], original[:10])
    assert positions[10, 0] - original[10, 0] == pytest.approx(0.0021)


@pytest.mark.parametrize("fault", ["duplicate", "future", "malformed", "lost", "partial", "stale"])
def test_invalid_balance_samples_are_not_evidence(measured, fault):
    data = {k: a.copy() for k, a in measured.sensors.items()}
    request = measured.execution.manifest["request"]
    if fault == "duplicate":
        data["optical_ns"][30] = 0
    elif fault == "future":
        data["optical_ns"][10] = 20_000_000
    elif fault == "malformed":
        data["optical_pose"][10] = np.nan
    elif fault == "lost":
        data["pressure_N"][1, 0] = np.nan
    elif fault == "partial":
        data["gyro_rad_s"] = data["gyro_rad_s"][:-1]
    else:
        data["interval_start_ns"][7] = 0
    with pytest.raises((ValueError, ControlError)):
        reconstruct(request, data)


@pytest.mark.parametrize("settings,cutoff", [(dict(delay_ms=50), 99), (dict(), 319)])
def test_long_visual_outage_revokes_before_expiry(program, settings, cutoff):
    with pytest.raises(ControlError, match="expired") as error:
        perform(program, sensors=settings, blackout=(0.12, 0.09), seed=42)
    s = error.value.execution.summary
    assert s["writes"] == s["acknowledgements"] == cutoff
    assert s["outcome"] == "unknown" and s["physical_outcome"] == "unknown"
    assert s["cause"] == "revoked" and s["help_requests"] == 1


def test_landing_confirmation_keeps_moving_after_one_false_hit():
    drift = Drift(0.0, 0.19, 1.0, confirm_s=0.002)
    drift.measure(3.7365, 0.0005, 0.035, 0.0, 1.7)
    assert drift.touched is None
    drift.measure(4.25, 0.0005, 0, 0.13, 1.2)
    assert drift.speed == 0.13
    for i in range(4):
        assert drift.touched is None
        drift.measure(5.49 + i * 0.0005, 0.0005, 0.6, 0.8, 0.0)
    assert drift.touched == pytest.approx(5.4915)
    assert drift.speed == 0.13


def test_spike_trials_keep_every_other_condition_paired():
    conditions = list(cases("spikes"))
    assert len(conditions) == 24
    assert len({c.seed for c in conditions}) == 12
    for old, new in zip(conditions[::2], conditions[1::2], strict=True):
        assert old.mode == "instant"
        assert asdict(old) | {"mode": "sensed"} == asdict(new)
        assert new.sensors.load_BW == pytest.approx(0.01)


@pytest.mark.parametrize(
    "cfg",
    [{"frame_ms": 0}, {"delay_ms": 1.1}, {"load_BW": -0.1}, {"gyro_rad_s": True}, {"speed": 0}],
)
def test_malformed_sensor_profile(cfg):
    with pytest.raises(ValueError):
        Calibration.parse(cfg)


def test_swing_after_landing_requires_calibrated_sensor_inputs(program):
    with pytest.raises(ValueError, match="calibrated body"):
        perform(program, mode="follow", sensors=Calibration())
    with pytest.raises(ValueError, match="calibrated body"):
        perform(prepare("zaku-launcher"), mode="follow")


def test_follow_limits_correction_to_observed_flight_and_reconstructs_all_commands():
    require_program("armed/zaku-launcher")
    program = prepare("zaku-launcher")
    m = instrumented_vehicle(program.body, 0.0005)
    ablation = balance_skill(program, m, "sensed", instrumented=True)
    assert ablation.foot is not None and ablation.follow is None
    result = perform(program, sensors=Calibration(), seed=20270416, push=Push(4.49, 0.073))
    request = result.execution.manifest["request"]
    profile = request["options"]["follow_profile"]
    assert result.report["passed"] and request["options"]["feedback"] == "follow"
    info, z = result.report["balance"], result.series
    events = info["transitions"]
    landing = next(i for i, event in enumerate(events) if event["phase"] == "landing")
    released, loaded = events[landing + 1 : landing + 3]
    assert (released["phase"], loaded["phase"]) == ("swing", "run")
    next_stance = info["stances"][loaded["index"]]
    active, _, _, effort = z["follow_foot"].T
    times = z["t"][active > 0]
    assert times[0] == pytest.approx(released["time_s"])
    assert times[-1] < min(next_stance["start"], loaded["time_s"])
    assert 0 < effort.max() <= profile["maximum_BW"] == 0.18
    assert not np.any(effort[active == 0])
    assert info["early_impulse_BW_s"] == 0
    assert result.report["min_margin_deg"] > 0
    _, actions = replay_control(request, result.sensors, program=program)
    np.testing.assert_array_equal(actions["follow_foot"], z["follow_foot"])
    np.testing.assert_array_equal(actions["request"], z["tau"])
    altered = request | {"options": request["options"] | {"follow_profile": None}}
    with pytest.raises(ValueError, match="Different balance settings"):
        replay_control(altered, result.sensors, program=program)


def test_follow_ablation_pairs_and_new_seeds():
    development = list(cases("follow")) + list(cases("retained"))
    assert len(development) == 44
    for name, count in (("quiet", 6), ("after", 24), ("unseen", 16), ("fine", 9)):
        pairs = list(cases(name))
        assert len(pairs) == 2 * count
        for a, b in zip(pairs[::2], pairs[1::2], strict=True):
            assert a.mode == "sensed" and b.mode == "follow"
            assert asdict(a) | {"mode": "follow"} == asdict(b)
    assert {c.seed for c in development}.isdisjoint(c.seed for c in cases("unseen"))
    assert all(c.step_us == 125 for c in cases("fine"))
    assert {c.blackout for c in cases("gaps")} == {(6.0, 0.02), (6.0, 0.08)}
