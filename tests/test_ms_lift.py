"""Checks on rocket metering, the measured lift geometry and the jump ledger."""
# ruff: noqa: E402

import csv
import json
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import G0, ISP
from ambac.twin.ms_crouch import Spring, flight_profile, pulse
from ambac.twin.ms_gravity import BIPEDS, model
from ambac.twin.ms_hoist import steady
from ambac.twin.ms_lift import bake, stance
from ambac.twin.ms_propulsion import RATIO, Engine, nozzle_groups
from ambac.twin.surface import Transfer, run, xml

F = Path(__file__).resolve().parents[1] / "results/film"


def rows(f):
    with (F / f).open() as inp:
        return list(csv.DictReader(inp))


def read(f):
    return json.loads((F / f).read_text())


def test_exhaust_momentum_and_pressure_split():
    motor = Engine()
    assert motor.speed == pytest.approx(19613.3)
    f = 55500 * G0
    r = motor.rate(f)
    assert r["flow_kg_s"] == pytest.approx(27.75)
    assert r["ideal_jet_W"] == pytest.approx(0.5 * f * motor.speed)
    assert motor.rate(f, 0.1 * f)["gas_m_s"] == pytest.approx(0.9 * motor.speed)
    assert motor.rate(f, -0.1 * f)["gas_m_s"] == pytest.approx(1.1 * motor.speed)
    for c in (0.0, -0.5, np.inf, np.nan):
        with pytest.raises(ValueError):
            Engine(c)
    with pytest.raises(ValueError):
        motor.kilograms(-1.0)
    with pytest.raises(ValueError):
        motor.rate(4.0, 4.0)
    assert nozzle_groups(0.0, 0.0, 900.0 * G0) == pytest.approx(1.0)


def test_uniform_change_retains_order_never_cancels_opposed_jets():
    table = rows("propulsion/ledger.csv")
    assert {r["group"] for r in table} == {
        "bound",
        "crouch",
        "turn",
        "priorities",
        "departure",
        "jump",
        "vertical",
        "tether",
        "equipment",
    }
    for r in table:
        assert float(r["kg_2000"]) == pytest.approx(RATIO * float(r["kg_220"]))
        assert float(r["scalar_Ns"]) == pytest.approx(Engine().speed * float(r["kg_2000"]))
        assert float(r["jet_MJ_10000"]) == pytest.approx(5.0 * float(r["jet_MJ_2000"]))
        assert float(r["kg_900"]) * 900.0 == pytest.approx(float(r["kg_220"]) * ISP)


@pytest.mark.parametrize("key", BIPEDS)
def test_fixed_joints_actually_eliminated_and_free_base_retained(key):
    m, q = stance(key)
    src = bake(m, model(key)[1], q)
    locked = mj.MjModel.from_xml_string(xml(G0, source=src))
    assert (locked.nv, locked.nu, locked.neq) == (6, 0, 0)
    d = mj.MjData(m)
    d.qpos[7:] = q
    e = mj.MjData(locked)
    mj.mj_forward(m, d)
    mj.mj_forward(locked, e)
    np.testing.assert_allclose(d.xipos, e.xipos, atol=1.0e-9)
    np.testing.assert_allclose(d.site_xpos, e.site_xpos, atol=1.0e-9)


def test_lift_and_landing_are_separate():
    for r in read("lift/fixed.json"):
        assert r["hover"] == r["lift"] == (r["trim_ratio"] > 1)
        if r["gravity"] == G0 and r["supply_x"] == 1:
            assert r["ideal_ratio"] < 1 and not r["lift"]
        if not r["allow_sole"]:
            assert r["foot_N"] == 0
    jump = read("lift/jump.json")
    assert len(jump) == 40
    for key in BIPEDS:
        for dt in (0.00025, 0.000125):
            a = {r["case"]: r for r in jump if r["vehicle"] == key and r["dt_s"] == dt}
            assert not a["moon_overrun"]["passed"]
            assert a["moon_free"]["passed"] == (key == "rx78")
            for x, y in (("moon_free", "moon_half"), ("earth_free", "earth_power")):
                assert a[x]["fuel_kg"] == 0
                assert a[y]["passed"] and a[y]["plume"] and a[y]["jet_gap"] > 0.25
                assert a[y]["range_m"] > a[x]["range_m"]
                assert a[y]["rise"] > a[x]["rise"]
                assert a[y]["trajectory_error"] < 0.01
            assert a["moon_sprint"]["passed"] and a["moon_sprint"]["range_m"] > 30


def test_one_arm_load_and_foot_polygon():
    modes = {r["pose"]: r for r in steady()}
    assert modes["above"]["in_support"] and modes["curl"]["in_support"]
    assert not modes["reach"]["in_support"]
    assert modes["curl"]["elbow_MNm"] > 2.5
    assert modes["reach"]["payload_shoulder_MNm"] > 4
    for r in rows("hoist/lift.csv"):
        assert r["passed"] == "True" and float(r["rise_m"]) > 2.87
        assert float(r["positive_work_MJ"]) >= float(r["payload_gravity_MJ"])
        assert float(r["reference_ratio"]) > 6


def test_asymmetric_thrust_profile_and_kinematic_time_of_flight():
    speeds = []
    for thrust in (0.0, 0.36, 1.8):
        s = Spring(settle_thrust=thrust)
        T, v, a, b = flight_profile(s)
        grid = np.linspace(0.0, T, 50001)
        u = s.vertical * pulse(grid, s, s.onset, a) + thrust * pulse(grid, s, b, T - s.onset)
        assert np.max(np.abs(u[(grid >= a) & (grid <= b)])) == 0
        assert s.v * T + np.trapezoid((T - grid) * (u - G0), grid) == pytest.approx(0.0, abs=1.0e-6)
        assert s.v + np.trapezoid(u - G0, grid) == pytest.approx(-v)
        speeds.append(v)
    assert speeds[0] > speeds[1] > speeds[2]


def test_runup_nozzle_and_ground_impulse_and_obstacle():
    flights = read("bound/clearance.json")
    assert len(flights) == 16
    for r in flights:
        expect = sum(
            r[k] for k in ("approach_vz", "floor_dvz_m_s", "jet_ground_dvz_m_s", "gravity_dvz_m_s")
        )
        assert abs(expect - r["vz"]) < 0.03
        assert r["main_Ns"] + r["foot_Ns"] + r["other_Ns"] == pytest.approx(r["impulse_Ns"])
        assert r["fuel_kg"] == pytest.approx(r["legacy_kg"] * RATIO)
        assert r["main_Ns"] > 0 and r["foot_Ns"] > 0
        assert (r["jet_ground_dvz_m_s"] > 0) == (r["case"] != "delayed")
        assert r["max_abs_y_m"] < 0.10
        if r["case"] == "running":
            assert r["passed"] and r["wall_margin_m"] > 0.35 and r["same_entry_coast_m"] < 36.0
            assert 36.0 < r["range_m"] < 37 and r["wall_top_m"] == 36.0
            assert len(set(j["limit_Nm"] for j in r["joints"])) >= 6
            assert r["demand"] == pytest.approx(max(j["utilization"] for j in r["joints"]))


def test_invalid_motor_inputs_are_rejected():
    for bad in ([1.0, 2.0, 3.0], np.full(20, -1.0), np.zeros(20), np.nan):
        with pytest.raises(ValueError, match="Invalid motor"):
            run(Transfer(), motor_scale=bad)


def test_coast_turn_braking_and_energy_storage_have_different_effects():
    records = read("crouch/catch.json")
    assert len(records) == 28
    for vehicle in BIPEDS:
        for dt in (0.0001, 0.00005):
            r = {p["case"]: p for p in records if p["vehicle"] == vehicle and p["dt_s"] == dt}
            a, b, c = r["coast"], r["trim"], r["catch"]
            assert a["contact_speed_m_s"] > b["contact_speed_m_s"] > c["contact_speed_m_s"]
            assert a["landing_kg"] == 0 and c["landing_kg"] > b["landing_kg"] > 0
            assert a["descent_absorbed_MJ"] > c["descent_absorbed_MJ"]
            assert abs(a["rise"] - c["rise"]) < 0.02
            assert c["passed"] and c["hold_angle"] < 0.1 and c["coast_impulse_Ns"] == 0
            assert 9.4 < c["coast_yaw_deg"] < 10.2 and abs(r["straight"]["coast_yaw_deg"]) < 1.0
            assert c["landing_g"] < a["landing_g"]
            assert r["wait"]["hold_charge_MJ"] == pytest.approx(c["start_generator_MW"] * 3.0)
            assert abs(r["now"]["rise"] - r["wait"]["rise"]) < 0.01
            assert c["kick_g"] < r["shallower"]["kick_g"]
            assert r["wait"]["ready_MJ"] < r["wait"]["buffer_required_MJ"]
