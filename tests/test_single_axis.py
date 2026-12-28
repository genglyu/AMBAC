"""Regression checks for the one-axis controls and independent reductions."""

from dataclasses import replace
from functools import lru_cache

import mujoco as mj
import numpy as np
import pytest

from ambac import planner, policy, reduced, splines
from ambac.cases import cases, jet_only
from ambac.dynamics import G0, ISP, JetPair, Plan, load_model, motor_effort, reference
from ambac.simulate import simulate


@lru_cache
def catalog():
    return {c.plan.name: c for c in cases()}


@pytest.mark.parametrize("platform,wheel", [(False, False), (True, False), (False, True)])
def test_free_base(platform, wheel):
    m = load_model(platform=platform, wheel=wheel)
    assert m.nv == 6 + m.nu
    assert m.joint(0).type[0] == mj.mjtJoint.mjJNT_FREE
    assert m.body_mass.sum() == 60000
    assert not m.opt.gravity.any()
    assert np.all(m.actuator_trnid[:, 0] > 0)
    assert not m.dof_damping.any()


def test_same_shoulders_different_net_rotation():
    p = catalog()["manual"].plan
    m = load_model(p.duration / 1600)
    single = simulate(m, replace(p, spread_deg=0.0)).validate(0)
    loop = simulate(m, p).validate(15)
    assert single.stats["yaw_max_deg"] > 15
    np.testing.assert_allclose(single.data["qpos"][:, 7], loop.data["qpos"][:, 7], atol=1.0e-9)
    assert loop.stats["propellant_kg"] == 0
    assert loop.stats["peak_trunk_H_Nms"] > 1.0e4
    assert loop.stats["peak_H_Nms"] < 0.01
    assert loop.stats["positive_work_J"] > 1.0e4
    assert abs(loop.stats["net_work_J"]) < 0.05


def test_free_flyer_yaw_prediction_and_reversal():
    m = load_model()
    b = planner.solve_swing(m, 15, 35)
    assert planner.predict(m, b, 35).geometric_deg == pytest.approx(15)
    assert planner.predict(m, -b, 35).geometric_deg == pytest.approx(-15)
    assert planner.solve_swing(m, 180, 35) is None
    c = policy.proposal(15, False)
    assert c.shape == (21, 2)
    np.testing.assert_allclose(c[::-1], policy.proposal(-15, False))
    ends = splines.path(c, np.array([0.0, 1.0 - 1.0e-12, 1.0]), 1, 10)
    np.testing.assert_allclose(ends, 0, atol=1.0e-9)


@pytest.mark.parametrize("mount", ["off", "hull", "wrist", "ankle", "platform"])
def test_reduced_inverse_dynamics(mount):
    platform = mount == "platform"
    m = load_model(platform=platform)
    d = mj.MjData(m)
    u = np.linspace(0.0, 1.0, 201)
    q, v, a = reference(Plan("load", 1, 28, 39, motion="platform" if platform else "yaw"), u)
    thrust = np.zeros(len(u))
    if platform:
        w, tau = reduced.platform(m, q, v, a)
        selected = [0, 1]
    else:
        vals = [x[:, [0, 3]] for x in (q, v, a)]
        selected = [0, 2, 3]
        if mount == "off":
            w, tau = reduced.humanoid(m, *vals)
        else:
            w, tau, scale = reduced.humanoid(m, *vals, goal=15.0, mount=mount, duty=0.3)
            thrust = scale * np.where(u < 0.3, 1.0, np.where(u >= 0.7, -1.0, 0.0))
    jets = JetPair(m, "off" if platform else mount)
    mass = np.empty((m.nv, m.nv))
    for i in range(0, len(u), 3):
        d.qpos[7:] = q[i]
        d.qvel[5] = w[i]
        d.qvel[6:] = v[i]
        mj.mj_forward(m, d)
        jets.apply(m, d, thrust[i])
        expected = motor_effort(m, d, a[i], mass)[selected]
        np.testing.assert_allclose(tau[i], expected, atol=3.0e-7, rtol=2.0e-12)


def test_jet_pair_matches_rigid_rotation_and_fuel():
    m = load_model()
    p = jet_only(m, 15, "jet")
    inertia = 314811.2
    assert p.duration == pytest.approx(np.sqrt(4 * inertia * np.deg2rad(15) / 7200))
    m.opt.timestep = p.duration / 400
    r = simulate(m, p).validate(15)
    assert r.stats["propellant_kg"] == pytest.approx(2000 * p.duration / (G0 * ISP))
    assert r.stats["final_com_speed_m_s"] < 1.0e-10
    assert r.stats["peak_trunk_H_Nms"] > 0


def test_reaction_wheel_angle_not_reset():
    item = catalog()["wheel"]
    r = replace(item, steps=1600).run()
    assert r.stats["propellant_kg"] == 0
    assert abs(r.stats["final_omega_deg_s"]) < 1.0e-5
    assert np.rad2deg(r.data["qpos"][-1, 7]) == pytest.approx(-15 * 314811.2 / 4500, rel=1.0e-6)


def test_model_refuses_unfeasible_and_unaligned_commands():
    with pytest.raises(ValueError):
        Plan("excess", 1, mount="wrist", force=1001)
    with pytest.raises(ValueError):
        simulate(load_model(0.01), Plan("alignment", 1, mount="wrist", force=100, duty=0.333))
    with pytest.raises(ValueError):
        simulate(load_model(0.013), Plan("partial", 1))
    with pytest.raises(AssertionError, match="requested_torque_Nm"):
        p = Plan("saturate", 1, 25, 16)
        simulate(load_model(1 / 200, torque_limit=100.0), p).validate()
    assert mj.get_mjcb_control() is None
