"""Regression checks for design datums, independent mass models and verified motion."""

# ruff: noqa: E402
import csv
from itertools import product
from xml.etree import ElementTree

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.authority import DIRECTIONS
from ambac.twin.build import compile_urdf
from ambac.twin.common import D2R, G0, ISP
from ambac.twin.design import FOLDER, NAMES, Design
from ambac.twin.design_data import DATA, ORDER
from ambac.twin.envelope import Envelope
from ambac.twin.mobility import read, statistics
from ambac.twin.morph_exit import FOLDER as LEGACY
from ambac.twin.mount_study import FOLDER as MOUNTS
from ambac.twin.mount_study import STUDIES, make
from ambac.twin.profile_attitude import CROSS, LIMIT, targets
from ambac.twin.profile_attitude import FOLDER as ATTITUDE
from ambac.twin.profile_attitude import NAMES as VEHICLES
from ambac.twin.profile_exit import FOLDER as EXITS
from ambac.twin.profile_exit import KEYS, setup
from ambac.twin.profile_study import TURNS, configure

SIZES = {
    "rx78": ("头顶高", 18.0, 60000, 55500, 20),
    "zaku": ("头顶高", 17.5, 74500, 51600, 20),
    "ball": ("全高", 12.8, 25000, 24000, 6),
    "zeong": ("全高", 17.3, 231900, 187000, 6),
    "oggo": ("长宽高", 7.8, 57800, 48400, 6),
}


def test_versioned_specifications():
    assert read(FOLDER / "catalog.json") == DATA
    assert list(DATA) == list(ORDER) == list(SIZES)
    for key, (datum, h, m, f, _) in SIZES.items():
        assert DATA[key]["datum"] == datum
        assert DATA[key]["height_m"] == h
        assert DATA[key]["gross_kg"] == m
        assert DATA[key]["thrust_kgf"] == f
        assert "bandai" in DATA[key]["height_source"]
        assert DATA[key]["estimate"] and DATA[key]["drawing"]
    assert DATA["rx78"]["mass_kind"] == DATA["rx78"]["thrust_kind"] == "proxy"
    assert DATA["zaku"]["thrust_alternate_kgf"] == 48500
    assert [DATA["oggo"][a + "_m"] for a in ("length", "width", "height")] == [11.6, 14.7, 7.8]


@pytest.mark.parametrize("key", ORDER)
def test_measured_models_are_articulated_at_the_published_datum(tmp_path, key):
    _, height, mass, thrust, n = SIZES[key]
    p = Design(key).compile(tmp_path)
    r = p.rig()
    robot = tmp_path / (key + ".urdf")
    assert not ElementTree.parse(robot).findall(".//mesh")
    assert p.xml == compile_urdf(robot) == (p.base / (key + ".xml")).read_text()
    assert mj.MjModel.from_xml_path(str(robot)).nq == r.m.nu == n
    assert r.m.nq == 7 + n and r.m.nv == 6 + n
    assert np.all(r.m.body_inertia[1:] > 0) and (r.m.opt.gravity == 0).all()
    assert r.mass == pytest.approx(mass)
    assert r.caps[~r.aux].sum() + r.bank == pytest.approx(thrust * G0)
    assert r.bank == pytest.approx(0.1 * thrust * G0)
    assert p.clearance([p.q]) > 0
    dims = p.extents(np.zeros(n))
    np.testing.assert_allclose(dims, p.data["extent_datum_m"], rtol=0, atol=1.0e-6)
    assert dims[2] == pytest.approx(height)
    assert len(p.adjacent_links()) == len(p.parts) - 1
    if n == 20:
        r.at(np.zeros(n))
        floor = -DATA[key]["heights_m"]["hip"]
        for s in ("l", "r"):
            for label, j in [
                ("shoulder", "shoulder_pitch"),
                ("elbow", "elbow"),
                ("hip", "hip_pitch"),
                ("knee", "knee"),
                ("ankle", "ankle_roll"),
            ]:
                i = r.m.joint(j + "_" + s).id
                assert r.d.xanchor[i, 2] - floor == pytest.approx(DATA[key]["heights_m"][label])
        assert r.main.sum() == 2 and r.leg.sum() == (8 if key == "rx78" else 6)
    if key == "oggo":
        np.testing.assert_allclose(dims, [11.6, 14.7, 7.8])
        b = Design(key, "deployed").compile(tmp_path / "extended")
        np.testing.assert_allclose(b.extents(b.q), [20.9, 14.7, 14.2])
        np.testing.assert_allclose(b.model.body_mass, p.model.body_mass)
        assert not np.allclose(b.model.body_inertia, p.model.body_inertia)
    r.at(p.q)
    sub = r.M[:6, :6]
    inertia = sub[3:, 3:] - sub[3:, :3] @ np.linalg.solve(sub[:3, :3], sub[:3, 3:])
    np.testing.assert_allclose(
        inertia, read(p.base / "envelope.json")["geometry"]["locked_inertia_kg_m2"]
    )
    assert np.linalg.eigvalsh(inertia).min() > 0


@pytest.mark.parametrize("mount", [False, True])
def test_each_stored_nozzle_vector_closes_force_torque_and_actuator_budgets(tmp_path, mount):
    folder = MOUNTS if mount else FOLDER
    variants = STUDIES if mount else NAMES
    rows = read(folder / ("summary.json" if mount else "fields.json"))["cases"]
    assert len(rows) == (9 if mount else 18)
    assert {(r["key"], r["pose"]) for r in rows} == {
        (k, v) for k, group in variants.items() for v in group
    }
    with np.load(folder / "sphere.npz") as sphere:
        u, w = sphere["directions"], sphere["weight"]
        assert len(u) == 10242
        for row in rows:
            k, mode = row["key"], row["pose"]
            ident = k + "_" + mode
            p = make(k, mode, tmp_path) if mount else Design(k, mode).compile(tmp_path)
            file = folder / ident if mount else p.base
            item = read(file / "envelope.json")
            env = Envelope(p.rig(), p.q, 0.5)
            with np.load(file / "envelope.npz") as solution:
                a, z = solution["accelerations"], solution["commands_kN"]
                np.testing.assert_array_equal(solution["moving"], env.ids)
                np.testing.assert_array_equal(solution["locked"], env.locked)
            np.testing.assert_array_equal(a, sphere[ident])
            assert not np.any(env.half[~env.rig.aux] < 0)
            y = a * env.rig.mass / 1000
            assert env.check(u, y, z)["torque_ratio"] <= 1.000001
            assert env.ray(u[571])[0] == pytest.approx(y[571], abs=0.0001)
            assert item["checks"]["dual_gap_N"] <= 0.03
            assert item["min_m_s2"] - 1.0e-6 <= np.min(a) <= np.max(a) <= item["max_m_s2"] + 0.002
            assert item["peak"]["upper_kN"] - item["peak"]["lower_kN"] <= 0.005001
            assert len(item["tests"]) == 8
            for k1, v in statistics(a, w).items():
                assert item[k1] == pytest.approx(v)
            assert max(v["error_m_s"] for v in item["tests"].values()) < 1.0e-5


def test_mount_changes_do_not_carry_mesh_inertia(tmp_path):
    for key, options in STUDIES.items():
        a = make(key, "ready", tmp_path)
        for mode in options[1:]:
            b = make(key, mode, tmp_path)
            np.testing.assert_array_equal(a.model.body_inertia, b.model.body_inertia)
            np.testing.assert_array_equal(a.model.body_mass, b.model.body_mass)
            if mode == "angle":
                np.testing.assert_array_equal(a.model.site_pos, b.model.site_pos)
            if mode in ("position", "projected", "uniform"):
                np.testing.assert_array_equal(a.model.site_quat, b.model.site_quat)
    assert len(read(MOUNTS / "summary.json")["zeong_unadjusted"]["blocked_main"]) == 7


def test_all_axes_stay_at_the_goal_throughout_the_unpowered_hold():
    rows = read(TURNS / "rows.json")
    primary = [s for s in rows if s["resolution"] == 6]
    assert len(primary) == 312 and len(rows) == 324
    keys = (*ORDER, "oggo_deployed")
    assert {(r["key"], r["mode"], r["index"]) for r in primary} == set(
        product(keys, ("ambac", "rcs"), range(26))
    )
    summary = read(TURNS / "summary.json")
    for row in rows:
        assert row["passed"] and row["hold_error_deg"] < 0.001 and row["hold_rate_deg_s"] < 0.001
        assert max(row["torque_frac"], row["speed_frac"], row["jet_frac"]) <= 1.000001
        if row["resolution"] != 6:
            assert row["index"] == 8
            continue
        np.testing.assert_allclose(row["axis"], DIRECTIONS[row["index"]])
        with np.load(TURNS / "records" / (row["id"] + ".npz")) as rec:
            t = rec["t"]
            cut = t >= row["total_s"] - 1.0e-8
            np.testing.assert_allclose(np.diff(t), 0.01, atol=1.0e-10)
            assert cut.sum() == 201 and not rec["u"][cut].any()
            assert np.linalg.norm(rec["velocity"][cut], axis=1).max() < 1.0e-5
            assert np.linalg.norm(rec["com"][cut], axis=1).max() < 1.0e-4
            assert np.linalg.norm(rec["qvel"][cut, 3:6], axis=1).max() < 0.001 * D2R
            q = rec["qpos"]
            rot = Rotation.from_quat(q[cut, 3:7], scalar_first=True)
            goal = Rotation.from_rotvec(np.asarray(row["axis"]) * D2R)
            assert np.max((rot * goal.inv()).magnitude()) < 0.001 * D2R
            if row["mode"] == "ambac":
                assert not rec["u"].any() and not row["fuel_kg"]
                if row["path"] == "closed":
                    np.testing.assert_allclose(q[0, 7:], q[-1, 7:], atol=1.0e-6)
            else:
                assert row["fuel_kg"] > 0
                assert np.max(np.ptp(q[:, 7:], axis=0)) < 1.0e-6
            assert row["fuel_kg"] == pytest.approx(rec["integrals"][-1, 9] / (G0 * ISP), abs=1.0e-7)
            assert row["work_kJ"] == pytest.approx(rec["integrals"][-1, 7] / 1000, abs=1.0e-6)
    for k, mode in product(keys, ("ambac", "rcs")):
        info = summary[k][mode]
        assert info["passed"] == info["attempted"] == 26 and not info["failed"]
        assert sum(info["paths"].values()) == 26
        assert info["refinement"]["hold_error_deg"] < 0.001
        if mode == "ambac":
            assert info["min_reserve"] > 0.05
    assert summary["oggo"]["ambac"]["paths"]["closed"] > 0
    assert summary["oggo_deployed"]["ambac"]["median_time_s"] < summary["oggo"]["ambac"]["median_time_s"]


@pytest.mark.parametrize("folder,count", [(LEGACY, 11), (EXITS, 7)])
def test_departure_gate_and_uninterrupted_three_axis_course(folder, count):
    report = read(folder / "summary.json")
    assert len(report["cases"]) == count
    assert report["cases"].keys() == report["half_step"].keys()
    if folder == EXITS:
        assert set(report["cases"]) == set(KEYS)
    for name, row in report["cases"].items():
        fine = report["half_step"][name]
        assert row["passed"] and fine["passed"]
        assert abs(row["fuel_kg"] - fine["fuel_kg"]) < 0.0001
        assert abs(row["speed_m_s"] - fine["speed_m_s"]) < 1.0e-6
        assert row["geometry"]["passed"] and row["hold_rate_deg_s"] < 0.001
        with np.load(folder / (name + ".npz")) as z:
            t = z["t"]
            v = z["velocity"]
            x = z["com"]
            assert t[-1] == pytest.approx(27.2)
            np.testing.assert_allclose(x[1120], [-60, 0, 0], atol=1.0e-4)
            np.testing.assert_allclose(v[1120], [-24, 0, 0], atol=1.0e-5)
            direction = Rotation.from_euler("ZY", [30.0, 15.0], degrees=True).apply([-1.0, 0.0, 0.0])
            np.testing.assert_allclose(
                v[-1], direction * row["exit_course"]["final_speed_m_s"], atol=0.00001
            )
            assert not z["u"][2520:].any() and not z["tau"][2520:].any()
            assert np.max(abs(x[2520:] - x[2520] - (t[2520:] - t[2520])[:, None] * v[2520])) < 1.0e-5
            vv = v[1120:2321:4]
            avg = (vv[1:] + vv[:-1]) / 2
            radius = np.linalg.norm(avg, axis=1) ** 3 / np.maximum(
                1.0e-12, np.linalg.norm(np.cross(avg, np.diff(vv, axis=0) / 0.04), axis=1)
            )
            assert row["exit_course"]["min_radius_m"] == pytest.approx(radius.min(), rel=1.0e-6)
            assert row["fuel_kg"] == pytest.approx(z["u"].sum() * 0.01 / (G0 * ISP), abs=1.0e-6)
            if folder == EXITS:
                pl, r, _ = setup(name)
                np.testing.assert_allclose(pl.levels, row["trim_N"], atol=0.00011)
                assert np.max(z["u"] - r.caps) < 0.001
                assert np.min(z["u"][2320:2520] - row["trim_N"]) > -0.001
                assert np.max(z["u"][2320:2520, r.aux].sum(1)) < 100
                # Compare with solver reaction in the moving body frames.
                assert np.max(abs(np.linalg.norm(z["gimbal"], axis=-1) - 1)) < 1.0e-8
                assert row["gimbal"]["main_angle"] < 15.0001 and row["gimbal"]["leg_angle"] < 10.0001
                assert (
                    row["gimbal"]["main_velocity"] < 30.0001 and row["gimbal"]["leg_velocity"] < 45.0001
                )


def test_dimension_and_coordinate_tables_in_straight_and_ready_poses():
    with (FOLDER / "dimensions.csv").open() as f:
        sizes = list(csv.DictReader(f))
    with (FOLDER / "coordinates.csv").open() as f:
        points = list(csv.DictReader(f))
    assert len(sizes) == 2 * len(VEHICLES)
    assert len(points) == sum(int(s["joint_count"]) + int(s["nozzle_count"]) for s in sizes)
    for s in sizes:
        name = s["key"]
        p, q, inv, _ = configure(name, 1.0)
        val = q if s["pose"] == "ready" else np.zeros_like(q)
        r = inv.rig
        x = r.at(val)
        np.testing.assert_allclose(
            [float(s["model_" + a + "_m"]) for a in "xyz"], p.extents(val), atol=1.0e-7
        )
        subset = [a for a in points if a["key"] == name and a["pose"] == s["pose"]]
        assert len(subset) == len(q) + r.ng
        for a in subset:
            if a["kind"] == "joint":
                j = r.m.joint(a["name"]).id
                pt, axis = r.d.xanchor[j], r.d.xaxis[j]
            else:
                j = r.names.index(a["name"])
                pt, axis = x.r[j], x.n[j]
            np.testing.assert_allclose([float(a[v + "_m"]) for v in "xyz"], pt, atol=1.0e-7)
            np.testing.assert_allclose([float(a["axis_" + v]) for v in "xyz"], axis, atol=1.0e-7)
            assert float(a["above_bottom_m"]) + float(s["bottom_z_m"]) == pytest.approx(pt[2], abs=1e-8)


def test_signed_witnesses_for_arbitrary_axis_including_gyroscopic_load():
    certificates = read(ATTITUDE / "certificates.json")
    assert [c["key"] for c in certificates] == list(VEHICLES)
    rng = np.random.default_rng(87)
    for c in certificates:
        _, q, _, r = configure(c["key"], 1.0)
        levels, loads = np.asarray(c["force_N"]), np.asarray(c["loads"])
        assert levels.shape == (9, 2, r.ng)
        assert np.min(levels) >= 0 and not np.any(levels[:, :, ~r.usable])
        assert r.names == c["valves"]
        np.testing.assert_allclose(c["joint_rad"], q)
        T = c["sufficient_s"]
        assert c["limit"] == LIMIT == 0.80
        assert (
            np.pi * 10 / np.sqrt(3) * c["L"] + (1.875 * np.pi) ** 2 * c["K"]
        ) / T**2 == pytest.approx(LIMIT)
        assert c["K"] == pytest.approx(np.linalg.norm(c["G"], 2))
        # Recompose a demand without calling the optimizer. Check physical
        # force, torque and shared supply on other axes and acceleration signs.
        for v, a in rng.normal(size=(48, 2, 3)):
            x = r.at(q, omega=v, alpha=a)
            coeff = np.r_[a, v * v, [v[i] * v[j] for i, j in CROSS]]
            select = (np.arange(9), (coeff < 0).astype(int))
            jets = abs(coeff) @ levels[select]
            peak = abs(coeff) @ loads[select]
            upper = c["L"] * np.linalg.norm(a) + c["K"] * np.dot(v, v)
            assert peak <= upper + 1.0e-8
            np.testing.assert_allclose(x.B @ jets, x.w, rtol=1.0e-9, atol=2.0e-5)
            assert np.max(jets - peak * r.caps) < 1.0e-5
            assert jets[r.aux].sum() <= peak * r.bank + 1.0e-5
            assert np.max(abs(x.tau - x.D @ jets) - r.effort * peak) < 1.0e-4


def test_inertial_targets_met_after_controller_and_motors_cut():
    data = read(ATTITUDE / "summary.json")
    examples = {k: (start, goal) for k, _, start, goal in targets()}
    expected = {(name, k, "rcs") for name, k in product(VEHICLES, examples)}
    expected.update((k, "combined", m) for k, m in product(VEHICLES, ("open", "closed")))
    assert {(r["key"], r["tag"], r["mode"]) for r in data["rows"]} == expected
    assert len(data["rows"]) == len(expected) == 60
    for row, other in zip(data["rows"], data["refined"], strict=True):
        assert row["id"] == other["id"]
        assert row["total_s"] == other["total_s"]
        assert other["step_s"] == pytest.approx(row["step_s"] / 2)
        assert abs(row["fuel_kg"] - other["fuel_kg"]) < 1.0e-5
        assert abs(row["work_kJ"] - other["work_kJ"]) < 0.01
        for record in (row, other):
            assert record["passed"] and record["clearance_m"] > 0
            assert record["reserve"] > 0.09998
            assert max(record[k] for k in ("P_error_Ns", "H_error_Nms")) < 0.002
            assert (
                max(record[k] for k in ("target_error_deg", "hold_rate_deg_s", "joint_drift_deg"))
                < 0.001
            )
            assert max(record[k] for k in ("speed_frac", "torque_frac", "jet_frac")) <= 1.000001
        with np.load(ATTITUDE / "records" / (row["id"] + ".npz")) as rec:
            start, target = examples[row["tag"]]
            cut = rec["t"] >= row["total_s"] - 1e-7
            assert cut.sum() == 51
            assert not rec["u"][cut].any() and not rec["tau"][cut].any()
            posture = rec["qpos"]
            orientation = Rotation.from_quat(posture[:, 3:7], scalar_first=True)
            assert (start.inv() * orientation[0]).magnitude() < 1.0e-10
            assert (target.inv() * orientation[cut]).magnitude().max() < 0.001 * D2R
            assert np.linalg.norm(rec["qvel"][cut, 3:6], axis=1).max() < 0.001 * D2R
            assert np.linalg.norm(rec["com"][cut], axis=1).max() < 1.0e-4
            assert np.linalg.norm(rec["velocity"][cut], axis=1).max() < 1.0e-5
            assert row["fuel_kg"] == pytest.approx(rec["integrals"][-1, 9] / (G0 * ISP))
            assert row["work_kJ"] == pytest.approx(rec["integrals"][-1, 7] / 1000)
            if row["mode"] != "rcs":
                assert not rec["u"].any()
                assert row["fuel_kg"] == 0 and row["work_kJ"] > 1
            else:
                assert row["fuel_kg"] > 0
                assert np.ptp(posture[:, 7:], axis=0).max() < 0.001 * D2R
            if row["mode"] == "open":
                assert row["endpoint_change_deg"] > 1
            else:
                np.testing.assert_allclose(posture[-1, 7:], posture[0, 7:], atol=0.001 * D2R)
