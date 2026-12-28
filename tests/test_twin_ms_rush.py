"""Recreate the dash trim from the surveyed mounts without a trajectory file."""

# ruff: noqa: E402
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import D2R, fk
from ambac.twin.ms_rush_plan import FORWARD, TILT, ray, rig, solve_trim, target


def test_rush_rig_exports_and_continuation(tmp_path):
    import xml.etree.ElementTree as ET

    import mujoco as mj

    from ambac.twin.controller import Request
    from ambac.twin.ms_rush import CASES, OUT, export_rigs
    from ambac.twin.ms_trials import read

    folder = tmp_path / "models"
    export_rigs(folder)
    masses = {"loaded": 64750.0, "retained": 61750.0, "shield": 3000.0}
    for label, mass in masses.items():
        model = mj.MjModel.from_xml_path(str(folder / (label + ".xml")))
        assert model.body_mass.sum() == pytest.approx(mass)
        if label != "shield":
            xml = ET.parse(folder / (label + ".urdf"))
            assert sum(float(m.get("value")) for m in xml.findall(".//inertial/mass")) == pytest.approx(
                mass
            )
            data = mj.MjData(model)
            mj.mj_forward(model, data)
            assert model.npair > 0 and data.ncon == 0
    if (OUT / "summary.json").exists():
        for name, move in CASES.items():
            state = read(OUT / name / "final_state.json")
            req = Request.parse({"state": state})
            assert req.craft.left_shield_kg == (masses["shield"] if move.retain else None)
            expected = masses["loaded" if move.retain else "retained"]
            assert req.craft.vehicle("native").mass == pytest.approx(expected)
            axes = req.export()["state"]["nozzle_axes"]
            for nozzle in ("main_l", "main_r"):
                np.testing.assert_allclose(axes[nozzle], state["nozzle_axes"][nozzle], atol=1.0e-12)


def test_retained_equipment_and_six_engine_trim(tmp_path):
    pair, (loaded, free, plate), drive = rig(tmp_path)
    assert loaded.mass == pytest.approx(64750.0)
    assert free.mass == pytest.approx(61750.0)
    assert plate.body_mass.sum() == pytest.approx(loaded.mass - free.mass)
    for craft in pair:
        h = craft.plant.data["left_hilt"]
        assert h["socket"] == 16
        assert sum(b["mass"] for b in h["boxes"]) == pytest.approx(250.0)
        assert craft.right_hand == dict(item="rifle", mass_kg=1500.0)
        assert h["beam"]["start_m"] > 1.2
    np.testing.assert_allclose(FORWARD, [np.cos(4 * D2R), -np.sin(4 * D2R), 0], atol=1e-13)
    tr = solve_trim(pair[1], free, drive)
    q = np.deg2rad(tr["q_deg"])
    u = np.zeros(free.ng)
    u[~free.aux] = tr["thrust_N"]
    np.testing.assert_allclose(u[~free.aux], free.caps[~free.aux], rtol=1e-5)
    np.testing.assert_allclose(
        free.at(q).B @ u, np.r_[free.mass * ray(TILT) * tr["acceleration_m_s2"], np.zeros(3)], atol=1e-4
    )
    axis = fk(pair[1].plant.joints, q)["fore_l"][1][:, 0]
    np.testing.assert_allclose(target().apply(axis), FORWARD, atol=2e-8)
    assert 7.12 < tr["acceleration_m_s2"] < 7.13
    assert tr["effort_ratio"] < 0.30
    assert tr["residual_Nm"] < 1e-4
    assert max(tr["gimbal_deg"]) < 15
    assert abs(q[12] - q[18]) > D2R


def test_live_trajectory_handoff_and_impulse(tmp_path):
    from ambac.twin.ms_armed import check_event
    from ambac.twin.ms_rush import CASES, EXHAUST_SPEED, fly, measure, release
    from ambac.twin.ms_rush_plan import BURN_S

    pair, plants, drive = rig(tmp_path)
    trim = solve_trim(pair[1], plants[1], drive)
    move = CASES["oblique"]
    dt = 0.002
    first, early, q = release(pair, plants, move, dt)
    z, motor, b, c = fly(plants, drive, trim, move, dt, first, q)
    row = measure(pair, plants, drive, move, trim, z, motor, early, b, c, "hybrid")
    assert row["numerical_pass"]
    ix = round(move.release / dt)
    event = check_event(pair, z, ix)
    np.testing.assert_allclose(event["shield"]["velocity_m_s"], row["shield_m_s"], atol=1e-8)
    np.testing.assert_allclose(
        z["velocity"][ix] * 61750.0 + z["twist"][ix, :3] * 3000.0, 0.0, atol=0.0005
    )
    np.testing.assert_allclose(np.diff(z["t"]), dt, atol=1.0e-10)
    assert not z["u"][: round(move.handoff / dt)].any()
    assert not z["u"][:b, :6].any()
    assert (z["u"][b:c, :6] > 26000.0).all() and not z["u"][b:, 6:].any()
    assert not z["u"][c:].any() and not z["tau"][c:].any()
    assert row["burst_fuel_kg"] == pytest.approx(sum(trim["thrust_N"]) * BURN_S / EXHAUST_SPEED)
    assert row["t60_s"] < 7 and row["cut_distance_m"] > 80
    assert row["final_rate_deg_s"] < 1.0e-5
    assert z["lit"][b] and not z["lit"][ix]


def test_reject_bad_timing_and_nonstationary_lift():
    from ambac.twin.ms_rush import LIFT, Move

    for t in (0.0, 1.13, float("nan")):
        with pytest.raises(ValueError):
            Move("bad", t, (0.0, -0.1, 0.0))
    with pytest.raises(ValueError):
        Move("bad", 2.0, (0.0, 0.1, 0.0), lift=LIFT)


def test_candidate_geometry_and_controls():
    from ambac.twin.ms_rush import CASES, CONTROLS, OUT
    from ambac.twin.ms_trials import read

    if not (OUT / "summary.json").exists():
        pytest.skip("Generate the full dash study first")
    rows = {a["name"]: a for a in read(OUT / "summary.json")}
    assert set(rows) == set(CASES) | set(CONTROLS)
    for name, move in CASES.items():
        summary = rows[name]
        assert summary["both_pass"] and summary["speed_diff_m_s"] < 1.0e-6
        for filename in ("result.json", "refined.json"):
            a = read(OUT / name / filename)
            assert a["strict_pass"] and a["proxy"]["passed"]
            assert a["surface"]["clear"] and a["surface"]["min_beam_gap_m"] > 0
            assert a["surface"]["min_hilt_gap_m"] > 0.09 and a["surface"]["adapter_gap_m"] > 0.0
            assert a["blade_s"] < a["ignition_s"] < a["t60_s"] < a["cut_s"]
            assert a["reaction_m_s"] == pytest.approx(np.linalg.norm(move.reaction), abs=1.0e-6)
            assert a["final_rate_deg_s"] < 1.0e-5
            assert a["peak_joint_rate_ratio"] < 1.0 and a["peak_torque_ratio"] < 1.0
            assert a["ablation"]["ambac"]["error_deg"] > 1.0
    for name in CONTROLS:
        assert not rows[name]["both_pass"]
        for filename in ("result.json", "refined.json"):
            a = read(OUT / name / filename)
            assert not a["strict_pass"] and not a["surface"]["clear"]
            assert a["first_intersection"] and "cut_speed_m_s" not in a
    assert rows["straight"]["kind"] == "proxy_plume"
    assert rows["aft"]["kind"] == "proxy_body"
    assert rows["oblique"]["t60_s"] < rows["drop"]["t60_s"]
    assert rows["gentle"]["joint_work_kJ"] < rows["oblique"]["joint_work_kJ"] * 0.12


def test_conservative_score_and_multiple_passages():
    from ambac.twin.ms_rush_scores import crossing, rank

    t = np.arange(4.0)
    z = {k: t for k in ("t", "speed", "fuel", "cross", "error")}
    z.update(integrals=np.tile(t[:, None] * 1000.0, (1, 10)), along=np.array([0.0, 8.0, -2.0, 9.0]))
    a = crossing(z, 4)
    assert a["time_s"] == a["work_kJ"] == 0.5
    b = dict(a, time_s=1.0, fuel_kg=0.1)
    assert rank([a, b], (0, 1, 0))[0]["time_s"] == 1.0
    assert rank([a, b], (1, 0, 0))[0]["time_s"] == 0.5
    assert all(r["pareto"] for r in rank([a, b]))
    with pytest.raises(ValueError):
        rank([a, b], (0, 0, 0))
    with pytest.raises(ValueError):
        rank([a, dict(b, distance_m=9.0)])
    with pytest.raises(ValueError):
        crossing(z, 12.0)


def test_retaining_shield_needs_new_trim_and_no_split(tmp_path):
    from ambac.twin.ms_rush import CASES, Move, release

    with pytest.raises(ValueError):
        Move("bad", 2.0, (0.0, 0.1, 0.0), retain=True)
    pair, plants, drive = rig(tmp_path, retain=True)
    assert plants[1].mass == pytest.approx(plants[0].mass)
    move = CASES["keep"]
    z, early, q = release(pair, plants, move, 0.002)
    assert move.release is None and not early["release_error"]
    assert z["t"].tolist() == [0.0]
    np.testing.assert_allclose(z["qpos"][0, 7:], q)
    trim = solve_trim(pair[0], plants[1], drive)
    assert 6.78 < trim["acceleration_m_s2"] < 6.8
    assert trim["residual_Nm"] < 1e-4


def test_payload_trim_response_and_gate_costs():
    from ambac.twin.ms_rush import CASES, OUT
    from ambac.twin.ms_rush_scores import PLANES, rank
    from ambac.twin.ms_trials import read

    if not (OUT / "response.json").is_file():
        pytest.skip("Generate the payload response table")
    data = read(OUT / "response.json")
    assert len(data) == 8
    for r in data:
        assert r["torque_ratio"] < 0.4
        if r["attached"] == r["trim_attached"]:
            assert r["moment_Nm"] < 0.0001 and r["angle_1s_deg"] < 1.0e-6
            assert r["dash_boost_only_m_s2"] == pytest.approx(r["initial_accel_m_s2"])
            assert r["dash_no_sole_m_s2"] < 2.0
        else:
            assert 119000.0 < r["moment_Nm"] < 123000.0
            assert 2.7 < r["angle_1s_deg"] < 3.3
    table = read(OUT / "crossings.json")
    for d in PLANES:
        rows = [r for r in table if r["distance_m"] == d]
        assert {r["name"] for r in rows} == set(CASES)
        assert rank(rows, (1, 0, 0))[0]["name"] == "oblique"
        assert rank(rows, (0, 0, 1))[0]["name"] == "keep"
        assert all(r["attitude_deg"] < 0.01 and r["speed_m_s"] > 18.0 for r in rows)


def test_exported_snapshots_and_timing_sweep():
    from ambac.twin.ms_rush import CASES, OUT
    from ambac.twin.ms_rush_scores import samples
    from ambac.twin.ms_rush_window import GATES, TICKS, variations
    from ambac.twin.ms_trials import read

    if not (OUT / "samples.json").exists():
        pytest.skip("Generate the dash study first")
    frames = read(OUT / "samples.json")
    assert set(frames) == set(CASES)
    for k, move in CASES.items():
        d = frames[k]
        assert len(d["t"]) == (6 if move.retain else 9)
        assert d["latched"][-1] == move.retain
        assert d["lit"][-1] and not d["lit"][0]
        row = read(OUT / k / "result.json")
        assert d["along"][-1] == pytest.approx(row["final_distance_m"])
        if (OUT / k / "flight.npz").is_file():
            with np.load(OUT / k / "flight.npz") as raw:
                assert samples(raw, row) == d
    if not (OUT / "window.json").exists():
        pytest.skip("Run ms_rush_window to check the retimed comparisons")
    rows = read(OUT / "window.json")
    assert len(rows) == 2 * len(TICKS) + len(GATES)
    clear = {}
    for row, (move, ticks, gate) in zip(rows, variations(), strict=True):
        assert (move.name, move.turn_s, ticks, gate) == tuple(
            row[k] for k in ("name", "turn_s", "ticks", "gate")
        )
        assert row["coarse"] == row["status"]
        if row["status"] != "clear":
            assert "t60_s" not in row
            continue
        clear[move.name, ticks] = row["t60_s"]
        assert row["time_diff_s"] < 2e-5
        if ticks == 0:
            expected = read(OUT / move.name / "refined.json")
            assert row["t60_s"] == pytest.approx(expected["t60_s"], abs=1e-7)
    assert {r["gate"] for r in rows if r["name"] == "side" and r["status"] == "clear"} == {"both"}
    assert ("keep", -1) not in clear and ("oblique", -2) not in clear
    assert (
        clear["oblique", -1]
        < clear["oblique", 0]
        < clear["oblique", 2]
        < clear["keep", 0]
        < clear["oblique", 3]
    )


def test_retimed_flight_catalog():
    from ambac.twin.ms_rush import OUT
    from ambac.twin.ms_rush_scores import PLANES, rank
    from ambac.twin.ms_trials import read

    folder = OUT / "retimed"
    if not (folder / "catalog.json").exists():
        pytest.skip("Run the timing replay")
    catalog = read(folder / "catalog.json")
    snapshots = read(folder / "samples.json")
    assert len(catalog) == len(snapshots) == 13
    flights = read(OUT / "crossings.json")
    for entry in catalog:
        name = entry["id"]
        assert len(entry["rows"]) == len(PLANES)
        r = read(folder / name / "refined.json")
        assert r["strict_pass"] and r["config"]["turn_s"] == entry["turn_s"]
        assert snapshots[name]["t"][-1] == pytest.approx(r["total_s"])
        for row in entry["rows"]:
            assert row["time_s"] == pytest.approx(r[f"t{row['distance_m']}_s"], abs=2.0e-5)
            flights.append(dict(name=name, **row))
    for distance in PLANES:
        group = [r for r in flights if r["distance_m"] == distance]
        assert len(group) == 19
        assert rank(group, (1, 0, 0))[0]["name"] == "oblique_1600ms"
        if distance == 60:
            assert [r["name"] for r in group if r["cross_m"] <= 0.20] == ["side"]
