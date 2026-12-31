"""Test both the sensing boundaries and actual compiled stride compositions."""

import numpy as np
import pytest
from conftest import require_program

from ambac.twin.control.gate import ControlError, replay
from ambac.twin.control.locomotion import Push, move, perform, prepare
from ambac.twin.control.primitives import COURSE, Balance, Drift, Phase, Recipe, Stance
from ambac.twin.control.session import Supervision
from ambac.twin.ms_course import WALL, paces, plan
from ambac.twin.ms_stride import combined, vehicle


@pytest.mark.parametrize(
    "text",
    [
        "",
        "jump",
        "run:3",
        "run:2 jump",
        "run:4 jump sprint:2",
        "run:2 accelerate run:2",
        "sprint:2 jump run:4",
        "walk:2",
    ],
)
def test_unavailable_motion_combinations_are_explicit(text):
    with pytest.raises(ValueError):
        Recipe.parse(text)


@pytest.mark.parametrize("key", ["rx78", "zaku"])
def test_original_course_is_a_composition_preserving_all_knots(key):
    require_program(key)
    run, fast = paces(key)
    data = plan(key)
    expected = combined(run, data["running"], fast, data["sprint"], data["hurdle"], data["accelerate"])
    x, f, walls = COURSE.compose(run, fast, data, WALL)
    np.testing.assert_array_equal(expected[0], x)
    np.testing.assert_array_equal(expected[1], f)
    assert walls == [WALL]
    double = Recipe.parse("run:4 jump run:4 jump run:4")
    x, f, walls = double.compose(run, fast, data, WALL)
    assert np.allclose([w[0] for w in walls], [43.6, 106.8])
    assert (len(f) - 1) * run.h == pytest.approx(15.84)
    assert double.roles.count("landing") == 2


def test_jump_needs_measured_takeoff_descent_and_new_support():
    phase = Phase((Stance("takeoff", 0, 0.01, 0.48), Stance("landing", 1, 2.3, 2.78)), 0.001)
    phase.update(0, 0, None, 0)
    for i in range(1, 2850):
        now = i * 0.001
        if 0.01 <= now <= 0.48:
            pressure = [2.0, 0.0]
        elif 2.30 <= now <= 2.78:
            pressure = [0.0, 2.0]
        elif 1.78 <= now < 1.782:
            pressure = [0.0, 2.0]  # short touch before the true landing
        else:
            pressure = [0.0, 0.0]
        phase.update(i, now, pressure, 9.0 - (now - 0.48) * 9.8)
    assert [row["phase"] for row in phase.transitions] == [
        "takeoff",
        "ascent",
        "descent",
        "landing",
        "swing",
    ]
    assert phase.transitions[3]["time_s"] >= 2.30
    assert phase.complete


@pytest.mark.parametrize("mode", ["missing", "stale", "late", "wrong", "bounce"])
def test_pressure_faults_never_advance_time_only_steps(mode):
    phase = Phase((Stance("run", 0, 0, 0.48),), 0.001)
    phase.update(0, 0, None, 0)
    errors = dict(
        missing="foot pressure",
        stale="repeated",
        late="deadline",
        wrong="Unplanned",
        bounce="Inadequate",
    )
    with pytest.raises(ControlError, match=errors[mode]):
        for i in range(1, 800):
            if mode == "stale":
                i = 0
            loads = [0.0, 0.0]
            if mode == "missing":
                loads = None
            if mode == "wrong":
                loads = [0.0, 1.0]
            if mode == "bounce" and i < 10:
                loads = [1.0, 0.0]
            phase.update(i, 0.001 * i, loads, 0.0)
    assert not phase.complete


def test_drift_is_signed_and_releases_after_contact():
    early = Drift(0.02, 0.5, 1.0)
    late = Drift(0.02, 0.5, 1.0)
    for d, remaining in ((early, 1.2), (late, 0.3)):
        d.measure(1.0, 0.001, 0.0, 0.02, remaining)
        assert d.reference(1.0) == (0.0, 0.0)
        d.measure(1.1, 0.001, 0.0, 0.15, remaining)
    assert early.reference(1.1)[0] > late.reference(1.1)[0]
    placed = early.reference(1.1)
    early.measure(1.2, 0.001, 0.4, -0.5, 0.0)
    assert early.reference(1.2) == pytest.approx(placed)
    assert early.reference(2.2)[1] < placed[1]
    assert abs(early.reference(20.0)[0]) < 1e-8


def test_unannounced_push_has_the_declared_impulse():
    m = vehicle("rx78", 0.0005)
    stimulus = Push(0.24, -0.12)
    series = stimulus.history(m, 1.6)
    assert not series[:480].any() and not series[640:].any()
    assert series.sum(0) * 0.0005 / m.body_mass.sum() == pytest.approx([0, -0.12, 0])
    with pytest.raises(ValueError, match="align"):
        Push(0.11111, 0.25).history(m, 1.6)


@pytest.fixture(scope="module")
def short():
    require_program("rx78")
    return prepare("rx78", "run:2")


def test_pressure_timestamps_and_submission_in_real_loop(short, tmp_path):
    result = perform(short)
    s = result.report["weftlark"]
    assert s["writes"] == s["acknowledgements"] == 3201
    assert s["outcome"] == "success" and s["physical_outcome"] == "unknown"
    assert len(result.report["stances"]) == 2
    observations = [e for e in result.execution.events if e["packet"]["event"]["op"] == "observe"]
    assert observations[0]["data"]["previous_load_N"] is None
    assert observations[0]["packet"]["event"]["values"][-1] == 0
    i = int(result.series["force"][:, 0, 2].argmax()) + 1
    data = observations[i]["data"]
    assert int(data["interval_start_ns"]) == (i - 1) * 500_000
    assert observations[i]["packet"]["event"]["values"][-1] == 1
    np.testing.assert_array_equal(data["previous_load_N"], result.series["force"][i - 1, :, 2])
    assert s["assessment"]["metrics"]["max_shift_m"] == 0
    result.save(tmp_path)
    assert replay(tmp_path) == s


def test_missing_pressure_blocks_first_dependent_motor_command(short, monkeypatch):
    observe = Balance.observe

    def drop(self, i, t, pressure, velocity, height):
        return observe(self, i, t, None if i == 3 else pressure, velocity, height)

    monkeypatch.setattr(Balance, "observe", drop)
    with pytest.raises(ControlError, match="foot pressure") as exc:
        perform(short)
    s = exc.value.execution.summary
    assert s["writes"] == s["acknowledgements"] == 3
    assert s["help_requests"] == 1 and s["cause"] == "revoked" and s["outcome"] == "unknown"


def test_platform_can_stop_the_composite_primitive(short):
    with pytest.raises(ControlError, match="vetoed") as exc:
        perform(short, supervision=Supervision(barrier=lambda seq: "veto" if seq == 5 else None))
    assert exc.value.execution.summary["writes"] == 4


def test_unloaded_course_corrects_an_unannounced_airborne_impulse():
    require_program("rx78")
    result = move("rx78", push=Push(4.14, 0.13))
    report = result.report
    assert report["passed"] and report["weftlark"]["outcome"] == "success"
    assert report["impulse_error_m_s"] < 0.03 and len(report["stances"]) == 16
    assert report["balance"]["max_shift_m"] > 0.05
    assert report["balance"]["applied_delta_v_m_s"] == pytest.approx(0.13)
    series = result.series
    before = series["t"] <= 4.14
    assert not series["balance_offset"][before].any()
    assert np.any(series["balance_offset"][~before, 0] > 0.05)
    assert report["hurdle"]["wall_gap_m"] > 0
    assert sum(e["phase"] == "landing" for e in report["balance"]["transitions"]) == 1


def test_profile_acts_only_on_a_detected_side_push_and_has_bounded_placement():
    from ambac.twin.control.placement import PROFILES
    from ambac.twin.control.primitives import LATERAL_DEADBAND

    profile = PROFILES["zaku-rifle"]
    for v in (-0.5, -0.03, 0, LATERAL_DEADBAND):
        assert profile.placement(v, LATERAL_DEADBAND) == 0
    assert 0 < profile.placement(0.035, LATERAL_DEADBAND) < profile.positive_limit_m
    assert profile.placement(0.9, LATERAL_DEADBAND) <= profile.positive_limit_m


def test_cross_mounted_loadouts_cannot_start_ground_programs():
    for key in ("zaku-rifle", "rx78-launcher"):
        with pytest.raises(ValueError, match="calibrated name"):
            prepare(key)


def test_loaded_positive_disturbance_keeps_joint_limits_through_handoff():
    require_program("armed/zaku-rifle")
    program = prepare("zaku-rifle")
    push = Push(4.23, 0.08)
    with pytest.raises(ControlError, match="outside body limits") as exc:
        perform(program, push=push, mode="shared")
    stopped = exc.value.execution.summary
    assert stopped["writes"] == stopped["acknowledgements"]
    assert stopped["outcome"] == "unknown" and stopped["cause"] == "vetoed"
    result = perform(program, push=push)
    row = result.report
    assert row["passed"]
    info = row["balance"]
    assert info["terminal_contact_BW_s"] < 0.1
    assert info["swing_corrections"] > 0
    z = result.series
    active, height, _, force = z["swing_foot"].T
    used = active > 0
    assert np.all(z["t"][used] >= z["t"][-1] - 0.21 - 1e-9)
    assert not np.any(force[~used])
    assert force.max() <= 0.45
    np.testing.assert_allclose(height[used], z["lowest"][used, 0], atol=1e-10, rtol=0)
    assert not z["balance_offset"][z["t"] <= push.time_s].any()
    np.testing.assert_array_equal(z["tau"], z["request"])
