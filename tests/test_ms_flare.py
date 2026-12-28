"""Check ballistic landing replanning without requiring a rerun of every contact."""
# ruff: noqa: E402

import json
from pathlib import Path

import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import G0
from ambac.twin.ms_flare import CASES, Approach, Flare, law

ROOT = Path(__file__).resolve().parents[1] / "results/film"


@pytest.mark.parametrize("stroke", [0.7, 1.15, 1.35, 1.46])
@pytest.mark.parametrize("fraction", [0.01, 0.12, 0.24, 0.5])
def test_profile_has_no_impulse_or_pull(stroke, fraction):
    v = 25.0
    duration, peak, change = law(v, stroke, fraction)
    times = np.linspace(0, duration, 8193)
    accel = change(times, 0)
    speed = change(times, 1)
    pos = change(times, 2)
    np.testing.assert_allclose([accel[0], speed[0], pos[0]], [-G0, -v, 0.0])
    np.testing.assert_allclose([accel[-1], speed[-1], pos[-1]], [0, 0, -stroke], atol=1.0e-9)
    assert min(accel + G0) >= -1.0e-10
    assert max(accel + G0) == pytest.approx(peak)
    assert np.trapezoid(accel, times) == pytest.approx(v, abs=1.0e-8)
    assert np.trapezoid(speed, times) == pytest.approx(-stroke, abs=1.0e-8)


@pytest.mark.parametrize("bad", [(0.0, 1.0, 0.3), (5.0, 0.0, 0.3), (2.0, 1.0, 0.9), (3.0, 1.0, 0.0)])
def test_bad_contact_plans(bad):
    with pytest.raises(ValueError):
        law(*bad)
    with pytest.raises(ValueError):
        Approach("rx78", Flare(loss=1.0))


@pytest.fixture(scope="module")
def trials():
    rows = json.loads((ROOT / "flare/approach.json").read_text())
    index = {(r["vehicle"], r["dt_s"], r["case"]): r for r in rows}
    assert len(index) == len(rows) == 4 * len(CASES)
    return index


@pytest.mark.parametrize("key", ["rx78", "zaku"])
@pytest.mark.parametrize("dt", [0.0001, 0.00005])
def test_landing_stress_and_equal_impulses(trials, key, dt):
    plans = {case: trials[key, dt, case] for case in CASES}
    baseline = next(
        r
        for r in json.loads((ROOT / "crouch/catch.json").read_text())
        if r["vehicle"] == key and r["dt_s"] == dt and r["case"] == "catch"
    )
    a = plans["reach"]
    assert a["passed"] and a["plume"] and a["body"]
    assert a["landing_g"] < baseline["landing_g"]
    assert a["travel_m"] - plans["flat"]["travel_m"] == pytest.approx(0.20, abs=0.002)
    assert a["fuel_kg"] == pytest.approx(baseline["fuel_kg"], abs=1.0e-7)
    assert a["planned_contact_s"] - a["cutoff_s"] == pytest.approx(0.068, abs=dt)
    assert a["avg_10ms_g"] < a["landing_g"]
    if key == "zaku":
        assert not plans["long"]["passed"]
        assert plans["long"]["demand"] > 1.0
    assert plans["long"]["rate"] > a["rate"]
    for drop in ("05", "10"):
        x = plans["retime" + drop]
        y = plans["fixed" + drop]
        for k in ("closing_height_m", "closing_v_m_s", "fuel_kg", "coast_yaw_deg"):
            assert x[k] == pytest.approx(y[k], abs=1.0e-8, rel=0.0)
        assert x["landing_drift_m"] < y["landing_drift_m"]
        assert x["passed"] and x["landing_drift_m"] < 0.02 and x["hold_angle"] < 0.1
        if drop == "10":
            assert not y["passed"] and y["landing_drift_m"] > 0.20
            assert y["timing_error_s"] < -0.003
            assert x["avg_10ms_g"] < y["avg_10ms_g"]
