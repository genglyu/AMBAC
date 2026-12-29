"""Choose a radial survey from two past pulses, then measure its effect."""

from copy import deepcopy

import numpy as np
import pytest

from ambac.twin.control.adaptive.body import PERIOD, STEP, calibrated
from ambac.twin.control.adaptive.excitation import (
    SPACED,
    UNLOADING_GAIN,
    loading_profile,
    probes,
    range_trend,
)
from ambac.twin.control.adaptive.reconstruction import (
    derive,
    images,
    measurements,
    recreate_probes,
)
from ambac.twin.controller import adapt
from scripts.study.damped_contact import cases


def condition(seed, count, trial):
    return next(
        c
        for c in cases(seed, count, (10,))
        if c["seed"] == trial
        and c["scene"]["attachment"]["damping_Ns_m"]
        and c["missing"]
        and c["motion"] == "transverse"
    )


def test_range_trend_keeps_initial_radial_motion_separate_from_acceleration():
    t = np.arange(17) * STEP
    initial, drift = range_trend(6.3 - 0.45 * t + 0.4 * t**2)
    assert initial == pytest.approx(-0.45)
    assert drift == pytest.approx(0.8)


def test_projected_stiffness_precision_matches_independent_design_matrix():
    rate, drift, acceleration, noise = 0, 0.45, 3.75, 15
    chosen, scores = loading_profile(rate, drift, acceleration, noise, 1000)
    assert len(scores) == 5 and chosen == (1, -0.75, -1, 0.75)
    assert chosen == loading_profile(-rate, -drift, -acceleration, noise, 1000)[0]
    for i, expected in enumerate(scores):
        # Integrate by recurrence. Withhold the last pulse in its entirety.
        design = []
        velocity, distance = rate, 0
        for pulse in [0, 0, 1, -i / 4, -1]:
            accel = drift + acceleration * pulse
            for _ in range(round(PERIOD / STEP)):
                design.append([1, distance, velocity])
                distance += STEP * velocity + 0.5 * accel * STEP**2
                velocity += accel * STEP
        assert noise * np.linalg.norm(np.linalg.pinv(design)[1]) == pytest.approx(expected)
    simple, costs = loading_profile(rate, drift, acceleration, 1, 1000)
    assert simple == SPACED and len(costs) == 1


@pytest.mark.parametrize("seed,n,trial", [(20270625, 16, 1491441676), (20270704, 24, 1360278797)])
@pytest.mark.parametrize("step", [0.005, 0.0025])
def test_measured_preload_and_speed_limit_unloading_under_strong_damping(seed, n, trial, step):
    c = condition(seed, n, trial)
    result = adapt(c["job"], c["scene"], noise=c["noise"], seed=c["seed"], step=step)
    assert result.report["weftlark"]["outcome"] == "success"
    probe = result.report["excitation"]
    assert probe["unloading_budget_m_s"] < probe["preload_N"] / UNLOADING_GAIN
    assert PERIOD * probe["pulse_accel_m_s2"] == pytest.approx(probe["unloading_budget_m_s"])
    assert np.max(result.series["force_N"]) < -5.0
    assert sum(probe["shape"]) == 0
    assert np.max(np.abs(np.cumsum(probe["shape"]))) == 1
    raw = measurements(result.observations, result.feedback)
    assert "excitation" not in raw
    reconstructed = derive(c["job"], raw)
    assert reconstructed.excitation == probe
    nominal = calibrated("rx78")
    torque = reconstructed.arrays["tau_Nm"][:6]
    np.testing.assert_allclose(torque.sum(axis=0), 0, rtol=0, atol=1e-7)
    extra = torque - probes(nominal)
    np.testing.assert_array_equal(extra[:2], 0)
    np.testing.assert_allclose(extra[2:], np.outer(probe["shape"], extra[2]), atol=1e-9)
    assert np.max(abs(extra) / nominal.effort) <= 0.10 + 1e-10


def test_estimate_a_weak_push_from_changed_motion_and_extra_observations():
    c = condition(20270701, 20, 670714228)
    result = adapt(c["job"], c["scene"], noise=c["noise"], seed=c["seed"])
    r = result.report
    assert r["weftlark"]["outcome"] == "success"
    survey = r["excitation"]
    assert survey["shape"] == [1, -0.75, -1, 0.75]
    assert np.argmin(survey["projected_sigma_N_m"]) == 3
    assert r["estimate"]["load_check_samples"] == 8
    assert r["estimate"]["stiffness_N_m"] >= 3 * r["estimate"]["stiffness_noise_N_m"]
    assert survey["precision"]["extra_ticks"] == 2
    raw = measurements(result.observations, result.feedback)

    def redo(data):
        model = calibrated("rx78")
        frames = list(images(data["frames"], model.n))
        return recreate_probes(model, frames, data["pulses"], data["noise"], False)

    _, expected, policy = redo(raw)
    later = deepcopy(raw)
    for frame in later["frames"][17:]:
        frame["object_m"][1] += 2
    later["pulses"][2]["accel_after_m_s2"][0] += 1
    _, changed, again = redo(later)
    assert policy == again == {k: v for k, v in survey.items() if k != "precision"}
    np.testing.assert_array_equal(changed, expected)
