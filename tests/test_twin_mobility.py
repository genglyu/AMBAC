"""Recheck the numerical atlas independently of the offline rendering code."""

# ruff: noqa: E402
from xml.etree import ElementTree

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.angular import acceleration
from ambac.twin.build import compile_urdf
from ambac.twin.common import D2R, G0, ISP
from ambac.twin.envelope import Envelope, grid
from ambac.twin.hybrid import BASE, GOAL
from ambac.twin.mobility import FOLDER, create, read, statistics
from ambac.twin.morph_study import setup
from ambac.twin.morphology import DIRECTORY, SPECS, Prototype
from ambac.twin.performance import kinematics
from ambac.twin.strategy import Loss


def test_quadrature_has_closed_outward_surface_and_spherical_moments():
    u, f, w = grid(4)
    assert len(w) == 2562 and len(f) == 5120 and min(w) > 0
    assert 1.0 == pytest.approx(w.sum(), abs=1.0e-12)
    assert min(np.linalg.det(u[f])) > 0.0
    np.testing.assert_allclose(w @ u, 0.0, atol=1.0e-12)
    np.testing.assert_allclose((u * w[:, None]).T @ u, np.eye(3) / 3, atol=1.0e-12)
    assert np.array_equal(u[:642], grid(3)[0])


@pytest.mark.parametrize("folder,count", [(FOLDER, 51), (DIRECTORY, 50)])
def test_all_saved_throttle_commands_meet_geometry_wrench_and_supply(folder, count, tmp_path):
    index = read(folder / "envelopes.json")
    assert len(index["cases"]) == count
    with np.load(folder / "sphere.npz") as samples:
        u, w = samples["directions"], samples["weight"]
        assert len(u) == 10242
        assert index["samples"] == len(u) * count
        for item in index["cases"]:
            key, pose, delay = item["key"], item["pose"], item["delay_s"]
            if folder == DIRECTORY:
                p, q = setup(key, pose, tmp_path)
                env = Envelope(p.rig(), q, delay)
            else:
                env = create(key, pose, delay)
            r = env.rig
            np.testing.assert_allclose(item["q_deg"], env.q / D2R, atol=1.0e-8)
            with np.load(folder / "solutions" / (item["id"] + ".npz")) as raw:
                np.testing.assert_array_equal(raw["moving"], env.ids)
                np.testing.assert_array_equal(raw["locked"], env.locked)
                z = raw["commands_kN"]
                a = raw["accelerations"]
            np.testing.assert_array_equal(a, samples[item["id"]])
            values = a * r.mass / 1000.0
            checks = env.check(u, values, z)
            assert item["checks"]["dual_gap_N"] <= 0.03
            assert checks["torque_ratio"] <= 1.000001
            assert np.min(a) >= item["min_m_s2"] - 1.0e-6
            assert np.max(a) <= item["peak"]["upper_kN"] * 1000.0 / r.mass + 1.0e-6
            assert item["weak"]["upper_kN"] - item["weak"]["radius_kN"] <= 1.1e-5
            assert item["peak"]["upper_kN"] - item["peak"]["lower_kN"] <= 0.005001
            for k, v in statistics(a, w).items():
                assert item[k] == pytest.approx(v)
            if delay > 0 and (prev := f"{key}_{pose}_0") in samples:
                assert np.max(samples[prev] - a) < 2.0e-6
            # Independent fresh solve in an oblique direction.
            j = 1371
            assert env.ray(u[j])[0] == pytest.approx(values[j], abs=0.0001)
            if delay == 0.5 and pose != "separating":
                for result in item["tests"].values():
                    assert result["error_m_s"] < 1.0e-5
                    assert result["measured"]["angle_deg"] < 1.0e-5


def test_zero_torque_presteering_and_shield_obstruction_are_different_constraints():
    rows = {r["id"]: r for r in read(FOLDER / "envelopes.json")["cases"]}
    for name in ("rx78", "zaku", "kit"):
        a = rows[name + "_ready_500"]
        b = rows[name + "_steered_500"]
        assert b["min_m_s2"] > a["min_m_s2"]
        assert b["max_m_s2"] < a["max_m_s2"]
        assert b["min_m_s2"] > 0.28
    loaded, blocked, clear, unarmed = (
        rows["rx78_" + k + "_500"] for k in ["loaded", "separating", "retained", "bare"]
    )
    assert [i["mass_kg"] for i in (loaded, blocked, clear, unarmed)] == pytest.approx(
        [64500, 61500, 61500, 60000]
    )
    assert loaded["min_m_s2"] < blocked["min_m_s2"] < clear["min_m_s2"] < unarmed["min_m_s2"]
    assert blocked["restrictions"]["rcs_side_l"]["obstacle"] == "free_shield"
    assert "rcs_side_l" not in clear["restrictions"]
    shoulder = read(FOLDER / "shoulder.json")
    assert shoulder["passive"]["last_blocked"]
    assert shoulder["balanced"]["clear_after_release_s"] == pytest.approx(2.018, abs=0.002)


def test_turn_radius_for_circle_and_straight_com_motion():
    t = np.arange(0.0, 4.0, 0.01)
    a = t / 3.0
    v = 3.0 * np.column_stack([np.cos(a), np.sin(a), a * 0.0])
    speed, acc, tangent, normal, r, valid = kinematics(t, v)
    np.testing.assert_allclose(speed, 3.0)
    np.testing.assert_allclose(tangent, 0.0, atol=1.0e-10)
    np.testing.assert_allclose(normal[valid], 1.0, atol=0.0002)
    np.testing.assert_allclose(r[valid], 9.0, atol=0.002)
    assert not valid[:10].any() and not valid[-10:].any()
    assert np.isinf(kinematics(t, np.tile([2.0, 0.0, 0.0], (len(t), 1)))[4]).all()


def test_mission_statistics_use_actual_speeds_and_preserve_low_speed_gaps():
    data = read(FOLDER / "missions.json")
    assert len(data["cases"]) == 86 and data["half_window_s"] == 0.10
    cases = {s["id"]: s for s in data["cases"]}
    with np.load(FOLDER / "profiles.npz") as curves:
        for id, m in cases.items():
            p = curves[id]
            assert not np.any((p[:, 4] > 0) & (p[:, 1] < 2.0))
            assert m["speed_m_s"] == pytest.approx(p[:, 1].max(), abs=2.0e-5)
            assert m["observed_s"] == pytest.approx(m["total_s"] + 2.0)
            if m["radius_min_m"] is not None:
                assert m["radius_min_m"] == pytest.approx(p[p[:, 4] > 0, 4].min())
                assert m["speed_at_min_m_s"] >= 2.0
            if not m["transfer_s"]:
                assert m["radius_min_m"] is None
    for k in ("rx78", "zaku", "kit"):
        x = cases[k + "_vector_fast"]
        assert 7.99 < x["radius_min_m"] < 8.03
        assert x["speed_at_min_m_s"] < x["speed_m_s"]
        assert x["mean_transfer_m_s"] == pytest.approx(84.0 / x["transfer_s"], rel=0.0001)
    assert cases["rx78_sequence"]["active_control_s"] == pytest.approx(5.92)
    assert cases["rx78_sequence"]["observed_s"] == pytest.approx(13.92)


def test_constant_heading_circle_was_completed_at_the_requested_speed():
    rows = read(FOLDER / "circles.json")
    assert len(rows) == 52
    coarse = {r["id"]: r for r in rows if r["step_s"] == 0.01}
    assert len(coarse) == 42
    for row in rows:
        assert row["passed"] and row["radius_error_m"] < 0.002
        assert row["radius_m"] == pytest.approx(row["lap_s"] * row["speed_m_s"] / (2 * np.pi))
        assert row["turn90_s"] == pytest.approx(row["lap_s"] / 4, abs=0.0002)
        assert row["accel_m_s2"] <= row["ideal_a_upper"] * 0.900001
        assert row["jet_frac"] <= 0.920001
        if row["step_s"] < 0.01:
            assert row["fuel_kg"] == pytest.approx(coarse[row["id"]]["fuel_kg"], rel=0.0001)
            continue
        with np.load(FOLDER / "circles" / (row["id"] + ".npz")) as z:
            v = z["velocity"]
            r = row["radius_m"]
            assert np.max(abs(np.linalg.norm(v, axis=1) - 3.0)) < 0.001
            assert np.max(abs(np.linalg.norm(z["com"] - [0.0, r, 0.0], axis=1) - r)) < 0.002
            assert np.ptp(z["qpos"][:, 7:], axis=0).max() < 1.0e-7
            if row["vector"]:
                g = z["gimbal"]
                assert np.max(abs(g[0] - g[-1])) < 1.0e-8
                assert np.max(row["gimbal"]["max_rate_deg_s"]) < 45.00001
    assert coarse["rx78_retained_500"]["radius_m"] < coarse["rx78_loaded_500"]["radius_m"]


@pytest.mark.parametrize("key", SPECS)
def test_prototypes_are_mechanical_urdfs_and_have_named_joint_and_jet_frames(tmp_path, key):
    p = Prototype(key).compile(tmp_path)
    r = p.rig()
    file = tmp_path / (key + ".urdf")
    assert not ElementTree.parse(file).findall(".//mesh")
    assert p.xml == compile_urdf(file) == (DIRECTORY / key / (key + ".xml")).read_text()
    m = mj.MjModel.from_xml_path(str(file))
    assert m.nq == r.m.nu == 6
    # Fixed jet frames in the URDF are massless. The converter maps those to sites.
    assert all((not m.body_mass[i]) == m.body(i).name.startswith("jet_") for i in range(1, m.nbody))
    assert np.all(m.body_inertia[m.body_mass > 0.0] > 0.0)
    assert np.all(r.m.body_inertia[1:] > 0.0)
    assert np.all(r.m.opt.gravity == 0.0)
    assert r.mass == pytest.approx(SPECS[key].gross_kg)
    assert r.caps[r.main].sum() + r.bank == pytest.approx(SPECS[key].thrust_kgf * G0)
    assert p.clearance([p.q]) > 0.0
    assert p.extents(np.zeros(6))[2] == pytest.approx(SPECS[key].height_m)
    if key == "oggo":
        np.testing.assert_allclose(p.extents(np.zeros(6)), [11.6, 14.7, 7.8])
        x = r.at(p.configuration("split"))
        np.testing.assert_allclose(
            x.n[r.main], np.array([[1.0, 0, 1.0], [1.0, 0, -1.0]]) / np.sqrt(2), atol=1.0e-9
        )


def test_unpowered_three_axis_rotations_end_at_rest_with_and_without_reset():
    turns = DIRECTORY / "turns"
    rows = read(turns / "rows.json")
    loops = read(turns / "loops.json")
    for k in SPECS:
        summary = read(turns / "summary.json")[k]
        assert min(summary["singular_values_deg_s"]) > 0.0
        for mode in ["rcs", "ambac"]:
            a = [
                r
                for r in rows
                if r["key"] == k
                and r["mode"] == mode
                and r["angle_deg"] == 1
                and r["resolution"] == 6
                and r["effort_gain"] == 1
            ]
            assert len(a) == 26 and all(r["passed"] for r in a)
            assert all(r["fuel_kg"] == 0.0 if mode == "ambac" else r["fuel_kg"] > 0.0 for r in a)
            assert all(max(r["hold_error_deg"], r["hold_rate_deg_s"]) < 0.001 for r in a)
        missed = {r["index"] for r in rows if r["key"] == k and not r["passed"]}
        fixed = {r["index"] for r in loops if r["key"] == k and r["mode"] == "loop_tail" and r["passed"]}
        assert fixed == missed
        closure = [r for r in loops if r["key"] == k and r["mode"] == "closed"]
        assert len({r["index"] for r in closure}) == 26
        assert all(
            r["reset_error_deg"] < 0.001 and r["final_error_deg"] < 0.001 and not r["fuel_kg"]
            for r in closure
        )
        J = np.array(read(turns / "rank.json")[k]["jacobian"])
        assert np.linalg.matrix_rank(J) == 3
    long = read(turns / "large/summary.json")
    assert len(long) == 24
    for r in long:
        assert r["passed"] and r["final_error_deg"] < 0.001 and r["reset_error_deg"] < 0.001
        if r["mode"] == "ambac":
            assert r["count"] >= 15 and not r["fuel_kg"]
            assert r["max_loop_error_deg"] < 0.001


def test_differential_pod_angle_does_not_promise_a_shorter_complete_turn(tmp_path):
    p = Prototype("oggo").compile(tmp_path)
    neutral = acceleration(p, p.q, 0, True)
    q = p.q.copy()
    q[[0, 3]] = [np.pi / 2, -np.pi / 2]
    couple = acceleration(p, q, 0, True)
    assert couple["angular_deg_s2"] > 10 * neutral["angular_deg_s2"]
    assert couple["translation_m_s2"] < 1.0e-7
    rows = read(DIRECTORY / "roll/summary.json")
    assert len(rows) == 24
    for row in rows:
        assert row["passed"] and row["reset_error_deg"] < 0.001
        assert row["total_s"] == pytest.approx(
            sum(row[v + "_s"] for v in ("prepare", "accelerate", "brake", "settle", "recover"))
        )
    data = {r["tilt_deg"]: r for r in rows if r["resolution"] == 4 and r["target_deg"] == 90}
    assert (
        data[90]["accelerate_s"] < data[0]["accelerate_s"] and data[90]["total_s"] > data[0]["total_s"]
    )


def test_simultaneous_jets_and_limb_motion_have_exact_same_time_and_endpoint():
    allrows = read(BASE / "trials.json")
    for k, v in read(BASE / "summary.json").items():
        rows = [s for s in allrows if s["key"] == k]
        assert len(rows) == 41 and all(s["passed"] for s in rows)
        assert v["fuel"]["fuel_kg"] <= v["elbows_fixed"]["fuel_kg"] <= v["locked"]["fuel_kg"]
        assert v["balanced"]["j_balanced"] <= v["locked"]["j_balanced"]
        for name, m in v.items():
            assert m["total_s"] == 8.0 and m["route_s"] == 6.0
            assert m["j_balanced"] == pytest.approx(
                Loss().total(m["total_s"], m["fuel_kg"], m["work_kJ"])
            )
            assert m["hold_error_deg"] < 0.001 and m["reset_error_deg"] < 0.001
            with np.load(BASE / (k + "_" + name + ".npz")) as z:
                rotation = Rotation.from_quat(z["qpos"][-1, 3:7], scalar_first=True)
                assert (GOAL.inv() * rotation).magnitude() < D2R * 0.001
                n = len(z["gates"])
                assert not np.any((z["u"][: n * 8 : 8] > 0.0001) & ~z["gates"])
                assert not np.any(z["u"][n * 8 :])
                assert z["integrals"][-1, 9] / (G0 * ISP) == pytest.approx(m["fine"]["fuel_kg"])
                assert z["integrals"][-1, 7] / 1000.0 == pytest.approx(m["fine"]["work_kJ"])
                if name == "fuel":
                    assert np.any(
                        (z["u"].sum(axis=1) > 1.0) & (np.linalg.norm(z["qvel"][:, 6:], axis=1) > 0.001)
                    )
