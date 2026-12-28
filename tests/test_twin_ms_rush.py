"""Recreate the dash trim from the surveyed mounts without a trajectory file."""

# ruff: noqa: E402
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import D2R, fk
from ambac.twin.ms_rush_plan import FORWARD, TILT, ray, rig, solve_trim, target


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
