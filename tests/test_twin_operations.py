"""Independent checks of complete trajectories, separation and contact mechanics."""

# ruff: noqa: E402
import json

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin import OUT
from ambac.twin.asset import Source
from ambac.twin.common import D2R, G0, ISP
from ambac.twin.effort import Vehicle
from ambac.twin.flight import norm
from ambac.twin.guard import ARMS, START, pose, projection, shadow
from ambac.twin.impulse import Throw
from ambac.twin.layout_exit import ENTRY, LAYOUTS, full_power
from ambac.twin.mechanical import GROSS
from ambac.twin.operations_export import DIR, SEALED
from ambac.twin.payload import models
from ambac.twin.retreat import AFT, DT, LEAN, PUSH, Exit, depart, horizon, ray, trim
from ambac.twin.retreat_study import BENDS, ESCAPES, HANDOVER, TIMING, delayed_exit
from ambac.twin.surface import FOOT, MOON, Jump, xml
from ambac.twin.surface_study import CASES, contiguous, sole_margins

RETREAT = DIR / "retreat"
SURFACE = DIR / "surface"
GEAR = OUT / "payload" / "maneuvers"


def report(path):
    return json.loads((path / "summary.json").read_text())


def test_shield_clips_in_front_of_panel_and_rotates_with_forearm():
    plate = dict(size=[1.0, 2.0, 2.0], center=[0.0, 0.0, 0.0])
    size = np.array([0.2, 2.0, 2.0])
    assert shadow([2.0, 0.0, 0.0], np.eye(3), size, plate)[0] == pytest.approx(4.0)
    assert shadow([-2.0, 0.0, 0.0], np.eye(3), size, plate) == (0.0, [])
    assert shadow([2.0, 1.0, 0.0], np.eye(3), size, plate)[0] == pytest.approx(2.0)
    assert shadow([2.0, 0.0, 0.0], np.eye(3), size, plate, [1.0, 1.0, 0.0])[0] == pytest.approx(1.2)
    with pytest.raises(ValueError):
        shadow([2.0, 0.0, 0.0], np.eye(3), size, plate, [-1.0, 0.0, 0.0])
    r = report(GEAR)
    cases = r["cases"]
    assert r["baseline"]["blocked"] == ["rcs_side_l"]
    for name, arm in ARMS.items():
        a = cases[name]
        q = pose(arm)
        np.testing.assert_allclose(q[:5] / D2R, a["q_end_deg"][:5], atol=1.0e-6)
        p = projection(q)
        for panel in ("chest", "head", "waist"):
            assert p[panel]["percent"] == pytest.approx(a["frontal"][panel]["percent"], abs=1.0e-5)
        assert a["fuel_kg"] == 0.0 and a["peak_rotation_deg"] < 1.0 and a["net_turn_deg"] < 1.0e-4
        assert not a["shoulder"]["last_blocked"] and a["shoulder"]["start_blocked"]
        assert 0.0 < a["shoulder"]["switches_s"][0] - a["start_s"] < 0.20
        assert np.max(abs(np.asarray(a["q_end_deg"])[9:] - START[9:] / D2R)) > 10.0
    assert cases["arm_only"]["net_turn_deg"] > 15.0
    q = pose(ARMS["guard"])
    assert projection(q)["chest"]["percent"] > 85.0
    q[4] = 0.0
    assert projection(q)["chest"]["percent"] < 5.0
    assert cases["escort"]["translation"]["blocked"] == ["rcs_chest_l"]
    assert cases["high"]["translation"]["blocked"] == []


def test_release_inverse_on_rebuilt_inertial_model(tmp_path):
    full, body, shield = plants = models(output=tmp_path, roll=True)
    assert full.mass == pytest.approx(body.mass + shield.body_mass.sum())
    assert full.m.joint(5).name == "elbow_roll_l" and full.m.nu == 21
    record = report(GEAR)["cases"]["compound"]
    q = np.asarray(record["q0_deg"]) * D2R
    target = np.asarray(record["target_velocity_m_s"])
    spin = np.asarray(record["requested_spin_Nms"]) * 0.001
    plan = Throw(plants, q)
    dq = plan.rates(target, spin)
    np.testing.assert_allclose(plan.delta @ dq, target, atol=1.0e-8)
    np.testing.assert_allclose(plan.spin @ dq, spin, atol=1.0e-8)
    assert np.all(np.abs(dq) <= plan.bounds + 1.0e-9)
    with pytest.raises(ValueError):
        plan.rates(target * 1.0e3, spin)


def test_release_impulses_match_free_body_linear_and_angular_momentum():
    r = report(GEAR)
    for name in ("sidestep", "retreat", "compound", "unbraked", "boosted"):
        a = r["cases"][name]
        b = r["half_step"][name]
        assert a["passed"] and b["passed"] and a["checks"]["passed"]
        assert a["stable"] == (name != "unbraked")
        assert max(a["release_error"].values()) < 1.0e-6
        t0 = round(a["release_s"] / a["step_s"])
        off = round(a["cut_s"] / a["step_s"])
        with np.load(GEAR / (name + ".npz")) as z:
            relative = z["t"][t0:] - z["t"][t0]
            vs = z["twist"][t0, :3]
            np.testing.assert_allclose(
                z["shield"][t0:, :3], z["shield"][t0, :3] + relative[:, None] * vs, atol=1.0e-7
            )
            retained = (z["retained_com"][-1] - z["retained_com"][off]) / (z["t"][-1] - z["t"][off])
            np.testing.assert_allclose(retained, a["target_velocity_m_s"], atol=1.0e-6)
            np.testing.assert_allclose(a["shield_kg"] * vs + a["retained_kg"] * retained, 0.0, atol=0.01)
            np.testing.assert_allclose(
                z["spin"][t0] + a["orbital_Nms"] + np.array(a["intrinsic_Nms"]), 0.0, atol=0.01
            )
            assert not z["u"][:t0].any() and not z["u"][off:].any()
            if a["stable"]:
                goal = Rotation.from_rotvec(a["target_rotvec_deg"], degrees=True)
                rot = Rotation.from_quat(z["qpos"][off:, 3:7], scalar_first=True)
                assert np.max((goal.inv() * rot).magnitude()) / D2R < 0.005
            if "control" in a:
                ctrl = a["control"]
                assert ctrl["passed"] and ctrl["total_s"] == pytest.approx(a["action_s"])
                np.testing.assert_allclose(ctrl["displacement_m"], a["displacement_m"], atol=0.0001)
                assert ctrl["fuel_kg"] > a["fuel_kg"]
        assert b["work_kJ"] == pytest.approx(a["work_kJ"], rel=1.0e-4)
    assert r["cases"]["unbraked"]["free_drift_deg"] > 34.0
    assert r["negative_control"]["first_contact_s"] > 3.0
    base, fast = (r["cases"][n] for n in ("sidestep", "boosted"))
    for k, scale in [("retained_speed_m_s", 2), ("work_kJ", 4), ("peak_Nm", 4), ("peak_power_kW", 8)]:
        assert fast[k] / base[k] == pytest.approx(scale, rel=1.0e-4)


def test_gimbal_trim_gives_full_thrust_with_opposing_moments():
    ids, axes, acc, levels = trim()
    rig = Vehicle("rx78")
    rig.steering = depart("dash")
    rig.steering_axes = axes
    x = rig.at(PUSH)
    assert np.array_equal(ids, np.flatnonzero(~rig.aux))
    force = x.n * levels[:, None]
    moment = np.cross(x.r - x.c, force)
    assert np.sum(levels[rig.main]) == pytest.approx(440000.0)
    assert np.sum(levels[rig.leg]) == pytest.approx(120000.0)
    assert not levels[rig.aux].any()
    assert moment[rig.main, 1].sum() > 1.0e6
    np.testing.assert_allclose(moment.sum(0), 0.0, atol=0.01)
    np.testing.assert_allclose(force.sum(0), ray(LEAN) * acc * GROSS, atol=0.01)
    assert 8.63 < acc < 8.64
    assert norm(force.sum(0)) < levels.sum()


@pytest.mark.parametrize("params", BENDS.values())
def test_angular_derivatives_of_banked_course_are_body_rates(params):
    az, el, span, over, direction = params
    plan = Exit(az, el, span, over, direction=direction)
    t = np.array([1.8, 3.7, 7.5, *np.linspace(9.1, 8.8 + span - 0.2, 20)])
    h = 1.0e-5
    _, omega, alpha, *_ = plan.basis(t)
    rm, wm, *_ = plan.basis(t - h)
    rp, wp, *_ = plan.basis(t + h)
    np.testing.assert_allclose((rm.inv() * rp).as_rotvec() / (2 * h), omega, atol=2.0e-8)
    np.testing.assert_allclose((wp - wm) / (2 * h), alpha, atol=2.0e-8)
    final = plan.basis([plan.T])
    np.testing.assert_allclose(final[0][0].apply(ray(LEAN)), plan.exit_axis, atol=1.0e-10)
    np.testing.assert_allclose(final[1], 0.0, atol=1.0e-10)
    np.testing.assert_allclose(final[2], 0.0, atol=1.0e-10)


def test_sparse_turn_planner_rejects_an_inconsistent_entry_and_reproduces_a_short_coast():
    from ambac.twin.retreat import CORRIDOR, RESERVE

    plan, velocity = delayed_exit("coast_004")
    options = dict(gate=(2, 30.0), reserve=RESERVE, no_advance=True, limit=CORRIDOR)
    with pytest.raises(ValueError, match="velocity"):
        horizon(plan, Vehicle("rx78"), entry_velocity=np.abs(velocity), **options)
    horizon(plan, Vehicle("rx78"), entry_velocity=velocity, **options)
    assert plan.max_violation < 1.0e-6
    np.testing.assert_allclose(plan.v[1 : len(velocity) + 1], velocity, atol=1.0e-7)
    assert norm(plan.v[-1]) == pytest.approx(122.50, abs=0.02)
    assert plan.p[len(velocity), 0] < -37.0


def test_every_retreat_from_rest_meets_actuator_limits_and_coasts_without_control():
    r = report(RETREAT)
    rig = Vehicle("rx78")
    assert len(r["cases"]) == len(ESCAPES) + 2 * len(r["distances_m"]) == 98
    for k, a in r["cases"].items():
        b = r["half_step"][k]
        assert a["passed"] and b["passed"] and a["geometry"]["passed"]
        assert a["step_s"] == 2 * b["step_s"] == 0.01
        assert abs(b["fuel_kg"] - a["fuel_kg"]) < 0.0002
        assert abs(b["work_kJ"] - a["work_kJ"]) < 0.001
        assert abs(b["rear_m"] - a["rear_m"]) < 0.00001
        assert max(a["torque_frac"], a["speed_frac"], a["jet_frac"]) < 1.00001
        assert max(a["normal_y_m"], a["normal_z_m"]) < 3.951
        assert a["gimbal"]["main_angle"] <= 15.00001 and a["gimbal"]["leg_angle"] <= 10.00001
        assert a["gimbal"]["main_velocity"] <= 30.00001 and a["gimbal"]["leg_velocity"] <= 45.00001
        with np.load(RETREAT / (k + ".npz")) as z:
            t, v, p, u = z["t"], z["velocity"], z["com"], z["u"]
            end = round(a["total_s"] / a["step_s"])
            assert t[-1] - t[end] == pytest.approx(2.0)
            np.testing.assert_allclose(v[0], 0.0, atol=1.0e-10)
            assert v[:, 0].max() < 0.0001
            assert not u[end:].any() and not z["tau"][end:].any()
            assert (u <= rig.caps + 0.0001).all() and np.min(u) >= -0.0001
            assert u[:, rig.aux].sum(1).max() < rig.bank + 0.001
            assert a["fuel_kg"] == pytest.approx(u.sum() * a["step_s"] / (G0 * ISP), abs=1.0e-6)
            np.testing.assert_allclose(
                p[end:], p[end] + (t[end:] - t[end])[:, None] * v[end], atol=1.0e-6
            )
            np.testing.assert_allclose(z["integrals"][:, :3], GROSS * v, atol=0.002)
            np.testing.assert_allclose(z["integrals"][:, 3:6], z["H"], atol=0.002)
            rot = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
            assert np.max((rot[end].inv() * rot[end:]).magnitude()) < 0.001 * D2R
            if k in ESCAPES:
                boost = end - round(2 / a["step_s"])
                np.testing.assert_allclose(u[boost:end, rig.main].sum(1), 440000.0, atol=0.01)
                np.testing.assert_allclose(u[boost:end, rig.leg].sum(1), 120000.0, atol=0.01)
                axis = v[end] / norm(v[end])
                np.testing.assert_allclose(
                    (v[end] - v[boost]) / 2.0, axis * r["trim"]["accel_m_s2"], atol=0.0001
                )
                if c := a["exit_course"]:
                    entry = round(a["stages"][1]["t_s"] / a["step_s"])
                    assert -p[entry, 0] > 29.999 and norm(v[entry, 1:]) < 0.0001
                    np.testing.assert_allclose(axis, c["direction"], atol=1.0e-6)
                    np.testing.assert_allclose(
                        z["force"][end - 1] / norm(z["force"][end - 1]), axis, atol=1.0e-6
                    )
                    s = v[entry : boost + 1 : round(DT / a["step_s"])]
                    mid = 0.5 * (s[:-1] + s[1:])
                    curve = norm(np.cross(mid, np.diff(s, axis=0))) / (DT * norm(mid) ** 3)
                    assert 1.0 / max(curve) == pytest.approx(c["min_radius_m"])
                    assert c["total_angle_deg"] == pytest.approx(
                        np.arccos(AFT @ axis) / D2R, abs=0.00001
                    )
            else:
                np.testing.assert_allclose(
                    p[end:], np.broadcast_to(AFT * a["distance_goal_m"], p[end:].shape), atol=0.0001
                )
                assert norm(v[end:]).max() < 0.00001
                assert rot[end:].magnitude().max() < 0.001 * D2R
                np.testing.assert_allclose(z["qpos"][end, 7:], z["qpos"][0, 7:], atol=1.0e-5)
                np.testing.assert_allclose(z["gimbal"][0], z["gimbal"][end], atol=1.0e-8)
    rows = r["cases"]
    assert rows["flip_28"]["total_s"] > rows["direct_28"]["total_s"]
    assert rows["flip_29"]["total_s"] < rows["direct_29"]["total_s"]
    assert rows["matched"]["total_s"] == rows["plain"]["total_s"]
    assert rows["matched"]["rear_m"] > rows["plain"]["rear_m"] + 99.0
    assert np.arccos(np.clip(rows["pitch"]["stages"][2]["forward"] @ AFT, -1.0, 1.0)) < 0.001 * D2R
    a = rows["arc"]["exit_course"]
    b = rows["mirror"]["exit_course"]
    np.testing.assert_allclose(
        np.array(a["exit_velocity_m_s"]) * [1, -1, 1], b["exit_velocity_m_s"], atol=1.0e-5
    )


def test_handover_sweep_uses_same_entry_and_exit_with_two_acceleration_levels():
    r = report(RETREAT)
    z = r["timing"]
    base = z[0]
    assert len(z) == len(TIMING) == 61
    index = round(HANDOVER / 0.01)
    with np.load(RETREAT / "turn_now.npz") as data:
        v0 = data["velocity"][: index + 1]
        p0 = data["com"][: index + 1]
    for row in z:
        k = row["id"]
        case = r["cases"][k]
        assert case["total_s"] == pytest.approx(22.8)
        assert case["exit_course"]["bank_deg"] == 180.0
        assert case["exit_course"]["pulse_deg"] == 58.0
        assert case["exit_course"]["total_angle_deg"] == pytest.approx(33.225942, abs=0.00001)
        assert row["max_violation"] <= 1.0e-6
        t = row["delay_s"]
        a = r["trim"]["accel_m_s2"] * row["level"]
        assert row["separation_m"] == pytest.approx(
            base["separation_m"] + base["entry_speed_m_s"] * t + 0.5 * a * t * t, abs=0.0001
        )
        assert row["entry_speed_m_s"] == pytest.approx(base["entry_speed_m_s"] + a * t, abs=0.0001)
        with np.load(RETREAT / (k + ".npz")) as data:
            np.testing.assert_allclose(data["velocity"][: index + 1], v0, atol=1.0e-7)
            np.testing.assert_allclose(data["com"][: index + 1], p0, atol=1.0e-7)
    best = max((a for a in z if a["separation_m"] >= 60.0), key=lambda x: x["final_speed_m_s"])
    assert best["id"] == "fire_088"
    assert best["turn_s"] == pytest.approx(8.92)
    assert best["final_speed_m_s"] == pytest.approx(111.23, abs=0.01)
    assert z[-1]["entry_speed_m_s"] > z[-2]["entry_speed_m_s"]
    assert z[-1]["final_speed_m_s"] < z[-2]["final_speed_m_s"]


def test_support_halfspaces_agree_with_independent_convex_hull():
    rng = np.random.default_rng(4581)
    feet = rng.normal(size=(33, 2, 3))
    R = Rotation.random(66, rng=rng).as_matrix().reshape(-1, 2, 3, 3)
    p = rng.normal(size=(33, 6, 2))
    result = sole_margins(feet, R, p)
    for i, (x, A) in enumerate(zip(feet, R, strict=True)):
        corners = np.array([(u * FOOT[0], v * FOOT[1], 0.0) for u in [-1.0, 1.0] for v in [-1.0, 1.0]])
        xy = (x[:, None] + corners @ A.transpose(0, 2, 1)).reshape(-1, 3)[:, :2]
        planes = ConvexHull(xy).equations
        margin = -(p[i] @ planes[:, :2].T + planes[:, 2]).max(1)
        np.testing.assert_allclose(result[i], margin, atol=1.0e-8)


def test_surface_is_contact_driven_and_airborne_arcs_are_ballistic():
    data = report(SURFACE)
    for k, s in CASES.items():
        a = data["cases"][k]
        b = data["half_step"][k]
        assert all(z["passed"] for z in data["step_sweep"][k])
        assert [q["step_s"] for q in data["step_sweep"][k]] == [0.001, 0.0005, 0.00025, 0.000125]
        assert a["step_s"] == 2 * b["step_s"] == 0.00025 and a["fuel_kg"] == 0.0
        model = xml(s.g, s.mu, a["step_s"])
        assert model == (SURFACE / (k + ".xml")).read_text()
        rig = mj.MjModel.from_xml_string(model)
        assert rig.nq == 27 and rig.nu == 20 and rig.body_mass.sum() == pytest.approx(GROSS)
        assert rig.jnt_type[0] == mj.mjtJoint.mjJNT_FREE and rig.neq == 0
        np.testing.assert_array_equal(rig.opt.gravity, [0.0, 0.0, -s.g])
        assert a["hold_speed_m_s"] < 0.005 and a["hold_deg"] < 0.1
        assert a["torque_fraction"] < 1.0 and a["speed_fraction"] < 1.0
        assert a["cop_reconstruction_m"] < 1.0e-8 and a["min_cop_margin_m"] > -0.0001
        assert b["work_kJ"] == pytest.approx(a["work_kJ"], rel=0.004)
        with np.load(SURFACE / (k + ".npz")) as z:
            N = np.stack([z["force_l"][:, 2], z["force_r"][:, 2]], axis=-1)
            t = z["t"]
            dt = t[1]
            assert np.min(N) >= -1.0e-6
            np.testing.assert_allclose(
                (N[:, :, None] * z["foot_cop"]).sum(1), N.sum(1)[:, None] * z["cop"], atol=1.0e-6
            )
            assert a["peak_normal_kN"] == pytest.approx(N.sum(1).max() * 0.001)
            assert z["com_margin"][z["double_support"]].min() > 0.0
            if not isinstance(s, Jump):
                assert np.min(N[t >= s.delay]) > 0.0
                assert a["min_cop_margin_m"] > 0.95 and a["side_excursion_m"] == pytest.approx(
                    0.31, abs=0.002
                )
                continue
            L, R = max(contiguous(N.sum(1) <= 0.0), key=lambda ij: ij[1] - ij[0])
            assert t[L] == a["takeoff_s"] and t[R] == a["touchdown_s"]
            assert abs(a["air_s"] - b["air_s"]) < 0.012
            ell = (t[L : R + 1] - t[L])[:, None]
            arc = z["com"][L] + ell * z["velocity"][L] + 0.5 * (ell**2) * rig.opt.gravity
            assert norm(z["com"][L : R + 1] - arc).max() < 0.00015
            # Check *actual* yaw change of the body, independent of the IK.
            r = Rotation.from_quat(z["qpos"][[L, R], 3:7], scalar_first=True)
            yaw = r.as_euler("ZYX", degrees=True)[:, 0]
            assert yaw[1] - yaw[0] == pytest.approx(s.yaw, abs=0.01)
            assert abs(z["H"][L, 2]) < 0.001
            assert np.ptp(z["H"][L : R + 1, 2]) < 0.01
            active = (t >= s.launch + s.delay_air) & (t <= s.land - s.delay_air)
            assert not N[active].any() and z["lowest"][active].min() > 0.0
            assert norm(np.ptp(z["H"][active], axis=0)) < 0.001
            assert norm(
                np.cumsum(z["moment"][:-1] * dt, axis=0) - z["H"][1:] + z["H"][0]
            ).max() == pytest.approx(a["H_residual_Nms"])
            if k == "left":
                assert s.g == MOON and a["rise_m"] > 1.35
                assert np.ptp(z["qpos"][active, 10]) / D2R > 10.0
                assert np.ptp(z["qpos"][active, 18]) / D2R > 15.0
    assert (
        data["cases"]["clear"]["min_stroke_clearance_m"]
        > data["cases"]["wide"]["min_stroke_clearance_m"] + 0.04
    )
    assert data["cases"]["left"]["work_kJ"] > data["cases"]["jump"]["work_kJ"]
    assert data["cases"]["shift_slow"]["min_cop_margin_m"] > data["cases"]["shift"]["min_cop_margin_m"]


def test_operation_glb_contains_baked_nozzle_channels_and_ground_clips():
    model = Source.__new__(Source)
    model.load(DIR / "operations.glb")
    doc = model.obj
    names = [a["name"].removeprefix("rx78_") for a in doc["animations"]]
    assert set(names) == set(SEALED) and len(names) == len(SEALED)
    for n, clip in zip(names, doc["animations"], strict=True):
        channels = clip["channels"]
        assert len(channels) == (22 if n in CASES else 32)
        stop = None
        for sampler in clip["samplers"]:
            t = model.array(sampler["input"]).ravel()
            values = model.array(sampler["output"])
            assert len(values) == len(t) and np.all(np.isfinite(values))
            assert abs(t[0]) < 1.0e-7 and np.all(np.diff(t) > 0.0)
            if stop is None:
                stop = t[-1]
            assert t[-1] == stop
            if values.shape[1] == 4:
                np.testing.assert_allclose(norm(values), 1.0, atol=1.0e-5)
        if n.endswith(("_adapt", "_replay")):
            m = report(DIR / "depletion")["cases"][n]
            expected = m["cut_s"] + 2.0
        else:
            directory = DIR / "layouts" if n in LAYOUTS else SURFACE if n in CASES else RETREAT
            m = report(directory)["cases"][n]
            expected = m["total_s"] + m.get("drift_s", 0.0)
        assert stop == pytest.approx(expected, abs=0.0001)


@pytest.mark.parametrize("name", LAYOUTS)
def test_same_rear_gate_then_full_power_in_three_layouts(name):
    key, variant, q, tilt = LAYOUTS[name]
    folder = DIR / "layouts"
    r = report(folder)
    a, b = r["cases"][name], r["half_step"][name]
    assert a["passed"] and b["passed"] and a["reserve"] > 0.05
    check = json.loads((folder / "surface_check.json").read_text())[name]
    assert check["passed"] and check["samples"] == 2721
    assert a["stages"][1]["t_s"] == pytest.approx(11.2)
    assert a["stages"][-1]["t_s"] == pytest.approx(25.2)
    x = Vehicle(key, variant)
    ids, target, accel, levels = full_power(name)
    from types import SimpleNamespace

    x.steering = SimpleNamespace(ids=ids)
    x.steering_axes = target
    s = x.at(q)
    F = s.n * levels[:, None]
    np.testing.assert_allclose(F.sum(0), GROSS * accel * ray(tilt), atol=1.0e-4)
    np.testing.assert_allclose(np.cross(s.r - s.c, F).sum(0), 0.0, atol=0.0001)
    assert abs(a["main_kNm"] + a["leg_kNm"]) < 1.0e-5
    with np.load(folder / (name + ".npz")) as z:
        enter, boost, cut = np.rint(np.array([11.2, 23.2, 25.2]) / z["t"][1]).astype(int)
        np.testing.assert_allclose(z["com"][enter], ENTRY[0], atol=0.0001, rtol=0.0)
        np.testing.assert_allclose(z["velocity"][enter], ENTRY[1], atol=0.00001, rtol=0.0)
        assert not z["u"][cut:].any() and not z["tau"][cut:].any()
        assert abs(z["qpos"][enter:, 7:] - q).max() < 1.0e-5
        u = z["u"][boost:cut]
        assert abs(u[:, x.main].sum(1) - 440000.0).max() < 0.001
        assert abs(u[:, x.leg].sum(1) - 120000.0).max() < 0.001
        if variant == "kit":
            for group in ("calf", "kit"):
                assert abs(u[:, x.groups == group].sum(1) - 60000.0).max() < 0.001
            with np.load(folder / "zaku_gate.npz") as other:
                np.testing.assert_allclose(other["qpos"][:, 7:], z["qpos"][:, 7:], atol=1.0e-7)
        actual = z["velocity"][cut]
        axis = Rotation.from_euler("ZY", [30.0, 15.0], degrees=True).apply(AFT)
        np.testing.assert_allclose(actual / norm(actual), axis, atol=1.0e-7)
        assert abs(norm(actual) - b["speed_m_s"]) < 1.0e-5
        assert abs(a["fuel_kg"] - b["fuel_kg"]) < 0.001
    for row in r["static"]:
        if row["id"] != name:
            continue
        if (row["pose"] == "rx_gate") != (key == "rx78"):
            assert row["axial_kN"] < 1.0e-4
        if row["pose"] == name:
            assert row["acceleration_m_s2"] >= accel - 1.0e-6


def test_red_exit_animation_keeps_native_and_retrofit_ports_separate():
    model = Source.__new__(Source)
    model.load(DIR / "zaku_operations.glb")
    doc = model.obj
    clips = {clip["name"]: clip["channels"] for clip in doc["animations"]}
    assert set(clips) == {"zaku_zaku_gate", "zaku_kit_gate"}
    for k, channels in clips.items():
        names = [doc["nodes"][item["target"]["node"]]["name"] for item in channels]
        assert len(channels) == (34 if "kit" in k else 30)
        assert sum(n.startswith("jet_kit") for n in names) == (4 if "kit" in k else 0)
        assert sum(n.startswith("jet_calf") for n in names) == 6
