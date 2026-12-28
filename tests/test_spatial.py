"""Three-axis physical invariants, endpoint constraints and controller limits."""

from dataclasses import replace

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

from ambac.dynamics import G0, ISP, load_model
from ambac.flight import fly
from ambac.guidance import correct, loop, proposal, seed
from ambac.mission import Mission, Options, Weights
from ambac.spatial import (
    ZERO,
    Arc,
    Connection,
    Maneuver,
    cross_inertia,
    integrate,
    model,
    path,
    quaternion,
    rotation,
)
from ambac.spatial_export import orientation, replay
from ambac.spin import mission_for


def test_stowed_spatial_inertia_preserved():
    matrices = []
    for m in (load_model(), model()):
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        M = np.zeros((m.nv, m.nv))
        mj.mj_fullM(m, d, M)
        matrices.append(M[:6, :6])
    np.testing.assert_allclose(*matrices, atol=1.0e-7)
    m = model()
    assert m.nu == 12 and m.nv == 18
    assert not m.opt.gravity.any()
    assert np.all(m.actuator_trnid[:, 0] > 0)
    assert m.body_mass.sum() == 60000
    np.testing.assert_allclose(Connection(m).initial, np.diag([1451747.2, 1241736.0, 314811.2]))


def test_point_force_allocator():
    rng = np.random.default_rng(129)
    sites = rng.normal(size=(24, 4, 3)) + 13
    tau = rng.normal(size=(24, 3)) * 1.0e4
    force = cross_inertia(sites, tau)
    np.testing.assert_allclose(force.sum(axis=1), 0.0, atol=2.0e-9)
    np.testing.assert_allclose(np.cross(sites, force).sum(axis=1), tau, atol=3.0e-9)
    np.testing.assert_allclose(cross_inertia(sites - 13, tau), force, atol=1.0e-8)


def test_shape_velocity_and_training_equations():
    torch = pytest.importorskip("torch")
    from ambac.learn_spatial import Geometry, integrate_tensor

    rng = np.random.default_rng(311)
    c = Connection()
    q, v = rng.normal(size=(2, 7, 33, 12))
    est = Geometry(c.m, torch.float64).velocity(torch.tensor(q), torch.tensor(v))
    I, link = c.momentum(q, v)
    exact = np.linalg.solve(I, -link[..., None])[..., 0]
    np.testing.assert_allclose(est.numpy(), exact, atol=1.0e-12)
    np.testing.assert_allclose(
        integrate_tensor(est).numpy(), integrate(exact).as_quat(scalar_first=True), atol=1.0e-12
    )


def test_non_commuting_and_inverse_paths():
    c = Connection()
    keys = proposal([3, -4, 14])
    np.testing.assert_allclose(path(keys, 80)[:, [0, -1]], 0.0, atol=1.0e-12)
    out = c.geometric(keys, 320)
    back = c.geometric(keys[[1, 0, 2]], 320)
    assert (out * back).magnitude() < 1.0e-12
    k = keys.copy()
    k[1] = k[0]
    assert c.geometric(k).magnitude() < 1.0e-12
    rot = Rot.from_rotvec(np.deg2rad([2.0, -6.0, 8.0]))
    tuned = correct(c, seed(rot), rot)
    assert (rot.inv() * c.geometric(tuned, 800)).magnitude() < 2.0e-8
    # Lie algebra increments cannot in general be summed as Euler angles.
    a = Arc(c, tuned, 200)
    naive = Rot.from_rotvec(np.trapezoid(a.geometric, dx=1 / 200, axis=0))
    assert (naive.inv() * rot).magnitude() > 0.005


@pytest.mark.parametrize(
    "goal",
    [
        [180.0, 0.0, 0.0],
        [0.0, 0.0, 180.0],
        [45.0, 90.0, 91.0],
        [18.0, -90.0, 119.0],
        [0.0001, -0.0003, 0.0],
        [0.0, 0.0, 0.0],
    ],
)
def test_any_axis_closed_shooting(goal):
    target = orientation(goal)
    c = Connection()
    keys, count = loop(c, target)
    actual = c.geometric(keys, 1200) ** count
    assert (actual.inv() * target).magnitude() < 2.0e-6
    assert np.max(np.abs(path(keys, 40)[:, [0, -1]])) < 1.0e-7
    assert (rotation(-np.asarray(quaternion(target))).inv() * target).magnitude() < 1.0e-12


def test_time_cost_scaling():
    e = dict(fuel=20.0, work=8.0e6)
    w = Weights(0.7, 2.0, 0.8)
    T = w.period(e, 0.1)

    def price(t):
        return w.loss(e["fuel"] / t, e["work"] / t**2, t)

    assert price(0.99 * T) > price(T) < price(1.01 * T)
    assert w.period(e, T + 1.0) == T + 1.0
    assert Weights(0, 0, 1).period(e, 2.0) == 2.0
    for bad in [(-1.0, 1.0, 1.0), (0.0, 1.0, 0.0), (1.0, np.nan, 1.0)]:
        with pytest.raises(ValueError):
            Weights(*bad)


def test_free_vs_closed_endpoint_and_simultaneous_motion():
    goal = orientation([23.0, -8.0, 6.0])
    opts = Options(Weights(0.0, 0.0, 1.0), "ambac")
    closed = Mission(goal, options=opts).run(steps=1000)
    free = Mission(goal, options=replace(opts, reset=False)).run(steps=1000)
    for r in (closed, free):
        s = r.stats
        assert s["hold_error_deg"] < 0.001
        assert s["simultaneous_xyz_fraction"] > 0.5
        assert s["final_joint_rate_deg_s"] < 0.001
        assert s["propellant_kg"] == 0.0
        assert s["peak_jet_N"] == 0.0
        assert s["min_clearance_m"] > 0.0
        assert s["elbow_l_deg"] + s["elbow_r_deg"] > 0
        assert s["knee_l_deg"] + s["knee_r_deg"] > 0
        assert s["hold_s"] == pytest.approx(2.0)
        assert r.data["hold"][-1, 0] == pytest.approx(2.0)
    assert closed.stats["joint_closure_deg"] < 0.001
    assert free.stats["joint_closure_deg"] > 10.0
    assert free.plan.duration < closed.plan.duration
    assert closed.stats["peak_H_Nms"] < 0.1


def test_rotated_start_hybrid_and_resource_accounting():
    start = orientation([170.0, 21.0, -10.0])
    goal = orientation([-100.0, 90.0, 87.0])
    mission = Mission(goal, start, Options(mode="hybrid"))
    r = mission.run(steps=1000)
    s, a = r.stats, r.data
    assert s["hold_error_deg"] < 0.001
    assert (rotation(a["qpos"][0, 3:7]).inv() * start).magnitude() < 1.0e-12
    assert s["propellant_kg"] == pytest.approx(s["impulse_Ns"] / (G0 * ISP))
    assert s["loss"] == pytest.approx(s["loss_time"] + s["loss_fuel"] + s["loss_work"])
    assert s["loss"] == pytest.approx(s["predicted_loss"], rel=5.0e-4)
    assert s["peak_jet_N"] <= 1000
    assert s["peak_gimbal_deg"] <= 55
    np.testing.assert_allclose(a["jet_force"].reshape(-1, 4, 3).sum(axis=1), 0.0, atol=1.0e-7)
    assert s["max_com_drift_m"] < 1.0e-5
    assert s["positive_work_J"] > 0
    rec = replay(r)
    assert len(rec["frames"]) == rec["stride"] * (rec["count"] + 1)
    assert rec["bodies"] == 9
    assert rec["stride"] == 117


def test_initial_spin_cannot_disappear_internally():
    spin = (2.0, -1.0, 3.0)
    target = orientation([17.0, -21.0, 33.0])
    with pytest.raises(ValueError, match="总角动量"):
        mission_for(target, options=Options(mode="ambac"), spin=spin)
    c = Connection()
    keys = seed(Rot.from_rotvec(target.as_rotvec() * 0.23))
    T = 22.0
    arc = Arc(c, keys, 640, 0.3).incoming(T * c.initial @ np.deg2rad(spin))
    h = arc.correction(target)
    p = Maneuver("spin", T, tuple(keys.ravel()), tuple(h), quaternion(target), duty=0.3, spin=spin)
    on = fly(p, steps=1000)
    off = fly(p, steps=1000, jets_disabled=True, check=False)
    off.validate(stationary=False)
    assert off.stats["final_H_Nms"] == pytest.approx(off.stats["initial_H_Nms"], rel=1.0e-6)
    assert off.stats["final_omega_deg_s"] > 1.0
    assert on.stats["initial_H_Nms"] > 50000.0
    assert on.stats["final_H_Nms"] < 0.01
    assert on.stats["hold_error_deg"] < 0.001
    assert on.stats["positive_work_J"] == pytest.approx(arc.measures(h)["work"] / T**2, rel=0.001)


def test_bad_inputs():
    for values in [[0, 0, 0, 0], [1, 2], [np.nan, 1, 0]]:
        with pytest.raises(ValueError):
            orientation(values)
    with pytest.raises(ValueError):
        Maneuver("invalid", 2.0, (0.0,) * 35 + (1.0,), ZERO, (1.0, 0.0, 0.0, 0.0), cycles=2)
    with pytest.raises(ValueError):
        Options(mode="invalid")
    with pytest.raises(ValueError):
        model(cap=0)
