"""Check force-driven motion, inertial scaling and the limits of a fixed stance."""

# ruff: noqa: E402
import csv
import json
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import G0
from ambac.twin.ms_balance import Challenge, play, start, tipping
from ambac.twin.ms_boost import free
from ambac.twin.ms_gravity import BIPEDS, REPORT, cases, model
from ambac.twin.ms_walk import Gait, plant, reference
from ambac.twin.surface import MOON, LegCurve, sole_geometry, xml

F = Path(__file__).resolve().parents[1] / "results/film"


def rows(file):
    with (F / file).open() as f:
        return list(csv.DictReader(f))


@pytest.mark.parametrize("k", BIPEDS)
def test_measured_soles_and_real_motor_limits(k):
    m = mj.MjModel.from_xml_string(xml(source=model(k)[1]))
    assert m.nq == 27 and m.nu == 20 and m.neq == 0
    assert m.jnt_type[0] == mj.mjtJoint.mjJNT_FREE
    assert m.body_mass.sum() == pytest.approx(60000 if k == "rx78" else 74500)
    points, size, spacing = sole_geometry(m)
    assert spacing > size[1] and min(size) > 1.0
    r = LegCurve(m, measured=True, pressure_x=-0.34)
    np.testing.assert_array_equal(points, r.centres)
    np.testing.assert_allclose(r.soles[:, 0], points[:, 0] - 0.34)
    assert len(set(m.actuator_ctrlrange[:, 1])) >= 6
    with pytest.raises(ValueError):
        LegCurve(m, measured=True, pressure_x=size[0])


@pytest.mark.parametrize("k", ("ball", "zeong", "oggo"))
def test_no_ground_claim_for_unlegged_craft(k):
    with pytest.raises(ValueError, match="legs"):
        cases(k)


def test_falling_frame_and_power_scaling():
    group = rows("gravity/freefall.csv")
    assert {x["vehicle"] for x in group} == set(BIPEDS)
    assert len(group) == 6
    for r in group:
        assert float(r["drop_m"]) == pytest.approx(0.5 * float(r["gravity_m_s2"]) * 1.28**2, abs=1e-8)
        assert float(r["peak_difference_deg"]) < 1.0e-7
        assert float(r["coast_s"]) == 2.0
    powers = rows("power/free.csv")
    assert len(powers) == 15
    for r in powers:
        x = float(r["speed_x"])
        ref = next(v for v in powers if v["vehicle"] == r["vehicle"] and float(v["speed_x"]) == 1.0)
        assert float(r["duration_s"]) * x == pytest.approx(float(ref["duration_s"]))
        assert float(r["work_kJ"]) == pytest.approx(float(ref["work_kJ"]) * x**2, rel=0.001)
        assert float(r["peak_power_kW"]) == pytest.approx(float(ref["peak_power_kW"]) * x**3, rel=0.001)
        assert float(r["hold_error_deg"]) < 0.001
    # The solver caches the nominal plant. Retiming one candidate must not
    # change the next candidate's motor ratings or nominal duration.
    a, b = [free(("rx78", scale)) for scale in (2, 4)]
    assert a["duration_s"] == pytest.approx(0.64)
    assert b["duration_s"] == pytest.approx(0.32)


def test_pressure_baselines_and_jump_control():
    items = json.loads((F / "gravity/contact.json").read_text())
    assert len(items) == 42
    for k in BIPEDS:
        batch = [x for x in items if x["vehicle"] == k]
        for dt in (REPORT / 2, REPORT):
            by = {x["id"]: x for x in batch if x["step_s"] == dt}
            for tag in ("lunar", "earth", "moon_stance", "earth_stance"):
                row = by[tag]
                assert row["passed"] and row["fuel_kg"] == 0.0
                assert row["torque_fraction"] == pytest.approx(
                    max(j["peak_command_Nm"] / j["rating_Nm"] for j in row["motors"].values())
                )
            assert by["lunar"]["turn_in_air_deg"] == pytest.approx(10.0, abs=0.05)
            assert by["lunar"]["retimed_rate_frac"] > 5
            assert by["earth"]["air_s"] < 0.25
            assert by["earth_stance"]["max_support_share"] > 0.8
            assert by["deep"]["torque_fraction"] > 1 and not by["deep"]["passed"]
            assert by["transfer_slow"]["max_support_share"] < 0.8
    strong = json.loads((F / "power/jump.json").read_text())
    assert len(strong) == 8
    for r in strong:
        if r["servo_x"] > 1:
            assert r["passed"] and r["air_s"] == pytest.approx(1.01, abs=0.01)
            assert r["turn_in_air_deg"] == pytest.approx(10.0, abs=0.05)


@pytest.mark.parametrize("key", BIPEDS)
def test_geometrical_control_and_footstep_preview(key):
    a = Challenge(key=key)
    b = Challenge(key=key, scale=0.1)
    full, small = tipping(a, start(a)), tipping(b, start(b))
    assert full["tip_s"] / small["tip_s"] == pytest.approx(np.sqrt(10.0), rel=1e-8)
    assert full["inertia"] / small["inertia"] == pytest.approx(1.0e5, rel=1e-7)
    m, v = plant(key, Gait())
    ref = reference(m, Gait(gap=0.4, swing=0.86, transfer=0.41, yaw=24.0, push_y=0.39))
    assert ref["residual"].max() < 0.001
    assert list(ref["steps"][:, 0]) == [0, 1, 0, 1]
    assert np.rad2deg(ref["ankle"][-1, :, 3]) == pytest.approx([24.0, 24.0])
    assert (ref["loads"][:, :, 2].sum(1) > 0.0).all()


def test_actual_delayed_ankle_control_and_refined_brackets():
    s = Challenge(gain=1.6, delta=0.06, dt=0.0015)
    p = start(s)
    earlier = play(s, p, 0.2, extra=14)[0]
    late = play(s, p, 1.1, extra=14)[0]
    assert earlier["recovered"] and not earlier["fall"]
    assert not late["recovered"] and late["fall"]
    brackets = json.loads((F / "balance/brackets.json").read_text())
    assert len(brackets) == 12
    for b in brackets:
        assert b["low_again"] and not b["high_again"] and not b["reentry"]
        assert b["high_T"] - b["low_T"] == pytest.approx(0.1)
    assert {v["gravity"] for v in brackets} == {G0, MOON}


def test_footsteps_require_lift_contact_and_settling_at_each_resolution():
    coarse = json.loads((F / "steps/gait.json").read_text())
    fine = json.loads((F / "steps/gait-refined.json").read_text())
    assert len(coarse) == 72 and len(fine) == 30
    for r in coarse + fine:
        assert r["vehicle"] in BIPEDS and r["fuel_kg"] == 0.0
        if r["case"] in ("tuned", "moon", "fast"):
            assert r["passed"] and r["clearance"] and r["balanced"]
            assert [v["side"] for v in r["footfalls"]] == list("lrlr")
            assert max(r["demand"], r["max_speed_fraction"]) < 1.0
            assert r["foot_travel_m"] < 0.04 and r["hold_deg"] < 0.15
            assert abs(r["final_yaw_deg"] - r["settings"]["yaw"]) < 0.15
        if r["case"] == "fast_stock":
            assert not r["passed"] and r["demand"] > 1.0
