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
