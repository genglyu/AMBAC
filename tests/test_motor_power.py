"""Checks independent of the browser and the offline candidate library."""

import numpy as np
import pytest

from ambac.twin.motor_power import RAMP, budget, envelope, joint_inertia, usage


@pytest.mark.parametrize("invalid", [0, -1, np.inf, np.nan])
def test_invalid_ratings_and_inertia(invalid):
    with pytest.raises(ValueError):
        budget(invalid)
    with pytest.raises(ValueError):
        envelope(budget(1), invalid, 0.3)
    with pytest.raises(ValueError):
        envelope(budget(1), 10, invalid)


def test_joint_and_total_positive_power_caps():
    rig = budget(1.0)
    assert (rig["generator_W"], rig["joint_W"], rig["combined_W"]) == (1000, 500, 800)
    # Starting from rest, braking on another joint, running in reverse,
    # and a rate sign change inside the tick.
    effort = np.array([[100, -100, -20], [100, -100, 30], [100, -100, -20]])
    before = [[0, 5, -2], [4, -4, 0], [0, 0, -2]]
    after = [[5, 2, 2], [4, -4, 1], [6, 0, 2]]
    watts, fraction = usage(rig, effort, before, after)
    np.testing.assert_array_equal(watts, [[500, 0, 40], [400, 400, 30], [600, 0, 40]])
    np.testing.assert_allclose(fraction, [1, 830 / 800, 600 / 500])


def test_stroke_has_a_finite_launch_and_constant_power_region():
    rig = budget(976)
    mass = np.array([1250.0, 75000.0, 100000.0])
    arc = np.deg2rad([4.0, 10.0, 120.0])
    result = envelope(rig, mass, arc)
    launch = np.minimum(arc / 2, RAMP)
    torque = result["start_torque"]
    np.testing.assert_allclose(result["acceleration"] * mass, torque)
    speed = np.sqrt(2 * launch * torque / mass)
    np.testing.assert_allclose(speed * torque, rig["joint_W"])
    # Integrating I*w^2 dw = P dq from the knee to the half stroke.
    distance = mass * (result["speed"] ** 3 - speed**3) / (3 * rig["joint_W"])
    np.testing.assert_allclose(distance + launch, arc / 2)
    np.testing.assert_allclose(envelope(rig, mass * 8, arc)["speed"], result["speed"] / 2)


def test_free_inertia_keeps_root_momentum_zero():
    rng = np.random.default_rng(901632)
    base = rng.normal(size=(14, 14))
    mass = base.T @ base + np.eye(14)
    inertia = joint_inertia(mass)
    for j in range(8):
        v = np.eye(14)[j + 6]
        locked = v @ mass @ v
        v[:6] = np.linalg.solve(mass[:6, :6], -(mass @ v)[:6])
        np.testing.assert_allclose((mass @ v)[:6], 0, atol=1e-12)
        assert 0 < inertia[j] < locked
        assert inertia[j] == pytest.approx(v @ mass @ v)
