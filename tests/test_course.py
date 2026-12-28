"""Numerical conventions for the 20-axis model, mutable mass, and redirection."""

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

from ambac.boost import get
from ambac.course import BASE, read, run
from ambac.course_search import prepare
from ambac.mission import Weights
from ambac.origin import Layout
from ambac.retarget import AXES, Window, phase_map, target_vector
from ambac.retiming import Clock, Profile
from ambac.soles import HOME, Rig
from ambac.spatial import rotation
from ambac.steering import FASTEST, Geometric, Path, aim, direction, pose, variation
from ambac.tank import VE, Tank, inertia, simulate_tank, trim


@pytest.mark.parametrize("v", [[1.0, 0, 0], [-1.0, 0, 0], [-1.0, 1e-8, 0], [4.0, -1.0, 3.0]])
def test_pointing_at_degenerate_and_general_directions(v):
    np.testing.assert_allclose(aim([1.0, 0, 0], v).apply([1.0, 0.0, 0.0]), direction(v), atol=1e-10)
    with pytest.raises(ValueError):
        direction([0.0, 0.0, 0.0])


def test_motion_gradient_includes_rotation_products_and_free_roll():
    r = Rig(90.0)
    turn = Path(**read(BASE / "fast.json")["plan"]["turns"][1])
    base = np.array(turn.q0)
    k = np.array(turn.keys)
    R, J = variation(r.c, base, k, 40)
    rand = np.random.default_rng(2964)
    dx = rand.normal(size=k.shape)
    h = 1e-6
    ref = pose(r.c, base, k, 40)
    assert (R.inv() * ref).magnitude() < 1e-11
    fd = (pose(r.c, base, k - h * dx, 40).inv() * pose(r.c, base, k + h * dx, 40)).as_rotvec() / (2 * h)
    np.testing.assert_allclose(J @ dx.ravel(), fd, atol=1.5e-5)
    z = Geometric(r.c, base, turn.relative, axis=turn.axis, finish=k[-1], controls=len(k), n=40)
    x = z.initial(k)[:-1]
    x[-1] = 0.28
    _, jac = z.residual_gradient(x)
    d = rand.normal(size=x.shape)
    fd = (z.residual_gradient(x + h * d)[0] - z.residual_gradient(x - h * d)[0]) / (2 * h)
    np.testing.assert_allclose(jac @ d, fd, atol=1.5e-5)


def test_positive_path_clock_and_rest_endpoints():
    r = Rig(90.0)
    p = prepare(r, "full90")
    m = Profile(r.c, p)
    slow = m.design(FASTEST, count=0)
    fast = m.design(FASTEST)
    assert fast.seconds < slow.seconds
    assert m.predict(fast)["torque"] < FASTEST.cap
    t = fast.samples(p, 800)
    np.testing.assert_allclose(t[0, 0], HOME, atol=1e-10)
    np.testing.assert_allclose(t[0, -1], p.end, atol=1e-10)
    np.testing.assert_allclose(t[1:, [0, -1]], 0.0, atol=1e-9)
    np.testing.assert_allclose(Clock.constant(1.3).samples(p, 320), p.samples(320, 1.3), atol=2e-9)
    with pytest.raises(ValueError):
        Clock.from_coefficients([0.0, 0.2, 0.4, 0.8])
    with pytest.raises(ValueError):
        Clock([1.0] * 4, 0.17).samples(p, 200)


def test_course_forward_replay_and_work_quadrature():
    rec = read(BASE / "fast.json")
    s, runs, hold = run(rec["plan"])
    a = s["stats"]
    assert len(runs) == 7
    assert a["work_J"] == pytest.approx(a["predicted_work_J"], rel=2e-4)
    assert a["end_speed_m_s"] < 1.0e-5
    assert a["hold_error_deg"] < 1.0e-4
    assert a["slack_fraction"] > 0.14999
    assert a["impulse_bound_kg"] < a["propellant_kg"]
    assert hold[-1, 0] == pytest.approx(2.0)
    for i, v in enumerate(runs):
        if i % 2 == 0:
            assert v.stats["propellant_kg"] == 0
            assert np.all(v.data["jet_force"] == 0.0)
        else:
            z = np.array(rec["plan"]["velocity"][i // 2])
            np.testing.assert_allclose(v.data["com_vel"][-1], z, atol=1.0e-5)
        if i:
            np.testing.assert_array_equal(v.data["qvel"][0], runs[i - 1].data["qvel"][-1])
    assert read(BASE / "flat.json")["stats"]["total_s"] > a["total_s"]
    loss = read(BASE / "trade.json")["stats"]
    assert loss["loss"] == pytest.approx(
        Weights().loss(loss["propellant_kg"], loss["work_J"], loss["total_s"])
    )


def test_tank_inertia_matches_independently_compiled_model():
    a = Rig(90.0)
    state = mj.MjData(a.m)
    state.time = 0.27
    state.qpos[7:] = HOME
    state.qvel[:] = np.linspace(0.5, -0.5, a.m.nv)
    q, v = state.qpos.copy(), state.qvel.copy()
    tank = Tank(a)
    for used in (32.0, 139.0, 334.0, 473.0):
        tank.set_mass(60000.0 - used, state)
        b = Rig(90.0, Layout(pack=3800.0 - used, gross=60000.0 - used))
        np.testing.assert_allclose(inertia(a.m), inertia(b.m), atol=1e-6)
        np.testing.assert_allclose(a.c.matrices(HOME[None]), b.c.matrices(HOME[None]), atol=1e-6)
        np.testing.assert_array_equal(state.qpos, q)
        np.testing.assert_array_equal(state.qvel, v)
        assert state.time == 0.27
        pose0, _ = get("full90")
        levels = trim(a, pose0)
        assert np.linalg.norm(a.fields(pose0, levels)[1]) < 0.01
    with pytest.raises(ValueError):
        tank.set_mass(60000.0)
    with pytest.raises(ValueError):
        tank.set_mass(50000.0)


def test_tank_motion_balance_and_replanning():
    rec = read(BASE / "full90.json")["plan"]
    r, trace = simulate_tank(rec, "adapt", 12, record=True)
    s = r["stats"]
    assert np.all(np.diff(trace[:, 0]) > 0.0)
    assert np.max(np.diff(trace[:, -1])) < 1.0e-6
    assert s["mass_kg"] == pytest.approx(60000.0 * np.exp(-(10 + np.sqrt(50)) / VE))
    assert s["max_angular_residual_Nms"] < 0.5
    assert s["max_linear_residual_Ns"] < 0.05
    assert s["max_velocity_error_m_s"] < 1e-5
    assert s["hold_error_deg"] < 1e-4
    assert read(BASE / "tank" / "blind.json")["stats"]["speed_m_s"] > 0.1


def test_switch_preserves_command_up_to_acceleration_and_realized_velocity():
    a = Window(0.35, 3.2, 1000)
    shift = target_vector(AXES["diag"], 3.0)
    edit, _ = a.steer(shift)
    assert np.linalg.norm(edit) > 0.0
    t = a.proposal(shift, delta=edit)
    result, runs, _ = a.verify(t)
    assert result["hold_error_deg"] < 1.0e-4 and result["propellant_kg"] == 0.0
    assert result["switch_spin_deg_s"] > 15.0
    assert result["clearance_m"] > 0.025
    assert result["accel_jump_rad_s2"] < 1.0e-9
    assert (rotation(t["goal"]).inv() * a.old * Rot.from_rotvec(shift)).magnitude() < 1.0e-8
    assert np.array_equal(runs[0].data["qvel"][-1], runs[1].data["qvel"][0])
    for extra in (0.0, 0.25, 2.0, 8.0):
        s = np.linspace(0.0, 1.0, 201)
        u, v, b = phase_map(s, a.remaining, extra)
        assert np.min(v) > 0.0
        np.testing.assert_allclose(
            u * a.remaining + extra * u**3 * (2.0 - u), s * (a.remaining + extra), atol=1.0e-10
        )
        assert b[0] == 0.0
        assert v[0] / (extra + a.remaining) == pytest.approx(1.0 / a.remaining)
