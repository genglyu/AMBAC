"""Observe longer only on low precision. Require fresh force evidence for a new law."""

from copy import deepcopy

import numpy as np
import pytest

from ambac.twin.control.adaptive.body import PERIOD
from ambac.twin.control.adaptive.compliance import complete_forces
from ambac.twin.control.adaptive.experience import practice
from ambac.twin.control.adaptive.identify import InsufficientEvidence, reconstruct
from ambac.twin.control.adaptive.load_track import recheck
from ambac.twin.control.adaptive.reconstruction import derive, measurements
from ambac.twin.control.gate import ControlError, replay
from ambac.twin.control.session import Supervision
from ambac.twin.controller import adapt
from scripts.study.adaptive_reconstruction import check_commands
from scripts.study.contact_observations import conditions
from scripts.study.damped_contact import cases


def condition(seed, count, number, *, missing=True, damping=True):
    return next(
        c
        for c in cases(seed, count, (10,))
        if c["seed"] == number
        and bool(c["scene"]["attachment"]["damping_Ns_m"]) == damping
        and c["missing"] == missing
        and c["motion"] != "transverse"
    )


def simulate(case, **kw):
    return adapt(case["job"], case["scene"], noise=case["noise"], seed=case["seed"], **kw)


def replay_both(trial, folder):
    trial.save(folder)
    assert replay(folder) == trial.execution.summary
    r = trial.report
    raw = measurements(trial.observations, trial.feedback)
    rebuilt = derive(r["request"], raw)
    assert r["excitation"] == rebuilt.excitation
    assert r["final_estimate"] == rebuilt.final_estimate
    assert r["load_reviews"] == rebuilt.reviews
    assert r["load_reviews"] == recheck(
        trial.observations, [{"frames": a["frames"]} for a in trial.feedback]
    )
    assert (
        check_commands(rebuilt, folder / "weftlark.jsonl.gz", r["weftlark"]["run"])
        == r["weftlark"]["writes"]
    )
    return rebuilt


@pytest.fixture(scope="module")
def weak():
    return condition(20270706, 32, 295678813)


@pytest.fixture(scope="module")
def extended(weak):
    return simulate(weak)


@pytest.mark.parametrize(
    "seed,count,number,parameter,ticks",
    [
        (20270706, 32, 295678813, "stiffness", 4),
        (20270718, 28, 109544430, "stiffness", 2),
        (20270726, 32, 948134239, "mass", 4),
    ],
)
@pytest.mark.parametrize("step", [0.005, 0.0025])
def test_low_precision_gets_one_bounded_passive_extension(
    seed, count, number, parameter, ticks, step, tmp_path
):
    c = condition(seed, count, number)
    trial = simulate(c, step=step)
    r = trial.report
    assert r["weftlark"]["outcome"] == "success"
    assert r["weftlark"]["physical_outcome"] == "unknown"
    assert r["weftlark"]["writes"] == 34 + ticks
    assert r["weftlark"]["acknowledgements"] == r["weftlark"]["writes"]
    assert r["weftlark"]["help_requests"] == 1
    d = r["excitation"]["precision"]
    assert d["extra_ticks"] == ticks and d["parameter"] == parameter
    assert d["relative_sigma"] > 0.20
    assert r["precision_ms"] > 0
    assert r["total_decision_ms"] == pytest.approx(r["precision_ms"] + r["decision_ms"])
    assert r["estimate"]["load_check_samples"] == 8
    assert r["estimate"]["load_fit_samples"] == 8 * (5 + ticks)
    assert r["estimate"]["com_time_s"] == pytest.approx((6 + ticks) * PERIOD)
    assert len(trial.observations["frames"]) == (6 + ticks) * 8 + 1
    assert len(practice(None, trial)["entries"][0]["response"]) == 15
    events = [p["packet"]["event"] for p in trial.execution.events]
    (request,) = [e for e in events if e["op"] == "ask"]
    (resume,) = [e for e in events if e["op"] == "resume"]
    assert int(request["at_ns"]) == (6 + ticks) * 40_000_000
    assert int(resume["at_ns"]) == (7 + ticks) * 40_000_000
    times = trial.series["t"]
    idle = (times >= 0.24 - 1e-8) & (times < (7 + ticks) * PERIOD - 1e-8)
    assert idle.sum() == (ticks + 1) * round(PERIOD / step)
    assert not trial.series["tau"][idle].any()
    rebuilt = replay_both(trial, tmp_path)
    assert rebuilt.phase(5) == "probe"
    assert rebuilt.phase(6) == "observe_load"
    assert rebuilt.phase(6 + ticks) == r["selected"]
    np.testing.assert_array_equal(rebuilt.arrays["tau_Nm"][6 : 6 + ticks], 0)


def test_missing_optional_observations_cannot_be_treated_as_a_short_survey(extended):
    raw = measurements(extended.observations, extended.feedback)
    raw["frames"] = raw["frames"][:49]
    raw["pulses"] = raw["pulses"][:6]
    with pytest.raises(InsufficientEvidence, match="Observation count"):
        derive(extended.report["request"], raw)


@pytest.mark.parametrize("change", ["motor", "read_twice", "missing", "fit", "holdout"])
def test_longer_survey_still_requires_all_sensors_and_a_held_out_interval(extended, change):
    o = deepcopy(extended.observations)
    pulses = o["pulses"]
    if change == "motor":
        pulses[6]["change_Nm"][0] += 1
    elif change == "read_twice":
        pulses[8]["accel_after_m_s2"][1] += 0.1
    elif change == "missing":
        pulses[7]["samples"].pop()
    elif change == "fit":
        pulses[5]["accel_after_m_s2"][0] += 1
    else:
        pulses[-1]["samples"][-1]["accel_m_s2"][1] += 0.1
    with pytest.raises(InsufficientEvidence):
        reconstruct(o)


@pytest.mark.parametrize(
    "supervision",
    [
        Supervision(sample_available=lambda tick: tick != 7),
        Supervision(barrier=lambda seq: "veto" if seq == 8 else None),
        Supervision(barrier=lambda seq: "reconnect" if seq == 8 else None),
    ],
)
def test_even_passive_observation_needs_current_authority(weak, supervision):
    with pytest.raises(ControlError) as stopped:
        simulate(weak, supervision=supervision)
    summary = stopped.value.execution.summary
    assert summary["outcome"] == "unknown"
    assert summary["writes"] == summary["acknowledgements"] == 7


@pytest.mark.parametrize("step", [0.005, 0.0025])
def test_sufficient_precision_does_not_extend_the_survey(step):
    trial = simulate(condition(20270718, 28, 1838111803), step=step)
    precision = trial.report["excitation"]["precision"]
    assert precision["relative_sigma"] < 0.20 and precision["extra_ticks"] == 0
    assert trial.report["weftlark"]["writes"] == 34
    assert trial.report["weftlark"]["outcome"] == "success"


def test_contradictory_force_does_not_buy_an_extra_observation():
    c = condition(20270726, 32, 1635218434)
    assert simulate(c).report["weftlark"]["outcome"] == "success"
    # Strengthen only the hidden damping until the same measured approach
    # contradicts the supported elastic response on the installed arm.
    c["scene"]["attachment"]["damping_Ns_m"] *= 2
    with pytest.raises(InsufficientEvidence, match="Force outside") as stopped:
        simulate(c)
    s = stopped.value.execution.summary
    assert s["outcome"] == "unknown" and s["writes"] == s["acknowledgements"] == 6


@pytest.mark.parametrize("missing", [False, True])
def test_acceleration_on_a_new_interval_can_confirm_speed_dependence(missing, tmp_path):
    c = condition(20270706, 32, 1915615643, missing=missing)
    trial = simulate(c)
    report = trial.report
    assert report["weftlark"]["outcome"] == "success"
    assert report["estimate"]["damping_Ns_m"] == 0
    (plan,) = trial.plan["replans"]
    assert plan["trigger"] == "velocity_response"
    assert plan["at_ns"] == 960_000_000 and plan["proposal_offset"] == 23
    fit = plan["snapshot"]["estimate"]["acceleration_fit"]
    before = fit["preliminary"]
    assert before["observed_s"] == pytest.approx(0.8)
    assert before["measured_intervals"] == 14 and fit["new_intervals"] == 4
    assert fit["max_new_force_sigma"] <= 4
    assert fit["damping_error_norm"] < 0.75 * fit["elastic_error_norm"]
    for item in (before, fit):
        assert item["damping_Ns_m"] >= 4 * item["optical_sigma_Ns_m"]
        assert item["check_force_error_N"] <= 4 * item["check_force_sigma_N"]
    expected = c["scene"]["attachment"]["damping_Ns_m"]
    damping = report["final_estimate"]["damping_Ns_m"]
    if missing:
        # On the installed arm, the noisy force check succeeds even
        # though the separate 5% damping-accuracy criterion fails.
        assert abs(damping / expected - 1) > 0.05
        assert damping == pytest.approx(404.19715, abs=0.01)
        assert abs(damping - expected) < fit["optical_sigma_Ns_m"]
        clean = simulate(dict(c, noise={})).report
        assert clean["final_estimate"]["damping_Ns_m"] == pytest.approx(expected, rel=0.05)
    else:
        assert damping == pytest.approx(expected, rel=0.05)
    assert report["weftlark"]["assessment"]["metrics"]["force_error_N"] < 15
    rebuilt = replay_both(trial, tmp_path)
    assert rebuilt.replans[0]["estimate"] == plan["snapshot"]["estimate"]
    baseline = simulate(condition(20270706, 32, 1915615643, missing=missing, damping=False))
    assert baseline.report["weftlark"]["outcome"] == "success"
    assert baseline.report["final_estimate"]["damping_Ns_m"] == 0
    assert not any(z["trigger"] == "velocity_response" for z in baseline.report["replans"])


@pytest.mark.parametrize("index", [140, 143])
def test_two_significant_fits_cannot_replace_better_predictions_from_a_spring(index):
    case = list(conditions(20270116, 8))[index]
    trial = simulate(case, fixed_probes=True)
    report = trial.report
    assert report["weftlark"]["outcome"] == "success"
    assert report["estimate"]["damping_Ns_m"] == 0
    assert report["final_estimate"]["damping_Ns_m"] == 0
    assert not any(plan["trigger"] == "velocity_response" for plan in report["replans"])


def test_force_validation_does_not_count_duplicate_or_missing_intervals():
    a = [(i * 8, 100.0, 0.5) for i in range(7, 21)]
    assert complete_forces(a, 161)
    assert not complete_forces(a[:-1], 161)
    assert not complete_forces(a + [a[-1]], 161)
    assert not complete_forces(a[:6] + a[7:], 161)
    assert not complete_forces(a[:-1] + [(160, np.nan, 0.1)], 161)
    assert not complete_forces(a[:-1] + [(160, 100.0, 0.0)], 161)


def test_noise_redraw_preserves_object_parameters_and_pairs():
    basic = list(cases(20270811, 2, (10,)))
    repeat = list(cases(20270811, 2, (10,), noise_seed=20270819))
    assert all(a["seed"] == b["seed"] for a, b in zip(repeat[::2], repeat[1::2], strict=True))
    for original, new in zip(basic, repeat, strict=True):
        assert original["seed"] == new["original_seed"] != new["seed"]
        for key in ("job", "scene", "group", "block", "motion", "noise", "missing"):
            assert original[key] == new[key]


@pytest.mark.parametrize("index", [128, 132, 134])
@pytest.mark.parametrize("step", [0.005, 0.0025])
def test_marginal_damping_can_be_refuted_by_two_passive_intervals(index, step, tmp_path):
    plan = list(cases(20270811, 24, (10,), noise_seed=20270821))
    spring = plan[index]
    assert spring["scene"]["attachment"]["damping_Ns_m"] == 0
    trial = simulate(spring, step=step)
    evidence = trial.report["excitation"]["precision"]
    assert evidence["parameter"] == "damping"
    assert 0.20 < evidence["relative_sigma"] <= 0.25
    assert evidence["extra_ticks"] == 2
    assert trial.report["estimate"]["damping_Ns_m"] == 0
    assert trial.report["final_estimate"]["damping_Ns_m"] == 0
    summary = trial.report["weftlark"]
    assert summary["outcome"] == "success"
    assert summary["assessment"]["metrics"]["force_error_N"] < 0.02 * spring["job"]["goal"]["force_N"]
    replay_both(trial, tmp_path)
    # The paired positive case has identical contact geometry and sensor noise.
    damped = plan[index + 1]
    assert damped["pair"] == spring["pair"]
    other = simulate(damped, step=step)
    assert other.report["weftlark"]["outcome"] == "success"
    assert not other.report["excitation"]["precision"]["extra_ticks"]
    assert other.report["final_estimate"]["damping_Ns_m"] == pytest.approx(
        damped["scene"]["attachment"]["damping_Ns_m"], rel=0.05
    )
