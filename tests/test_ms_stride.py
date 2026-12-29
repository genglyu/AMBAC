"""Independent checks for the continuous, unpowered course."""
# ruff: noqa: E402

import json
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import G0
from ambac.twin.ms_course import KEYS, paces, plan
from ambac.twin.ms_stride import combined, euler_map, evaluate, vehicle

RESULTS = Path(__file__).resolve().parents[1] / "results"
OUT = RESULTS / "motion"


@pytest.mark.parametrize("key", KEYS)
def test_renderer_matches_plant(key):
    m = vehicle(key)
    rig = json.loads((RESULTS / "film" / "replay" / f"{key}.json").read_text())
    for i, link in enumerate(rig["joints"], start=1):
        assert link["name"] == m.joint(i).name
        np.testing.assert_allclose(link["origin"], m.body_pos[m.jnt_bodyid[i]], atol=1e-8)
        np.testing.assert_allclose(link["axis"], m.jnt_axis[i])
    samples = json.loads((OUT / f"{key}.json").read_text())
    t, q = np.array(samples["t"]), np.array(samples["q"])
    assert t[0] == 0 and t[-1] == 13.48 and np.all(np.diff(t) > 0)
    assert q.shape == (len(t), m.nq)
    d = mj.MjData(m)
    for i in range(0, len(t), 13):
        d.qpos[:] = q[i]
        mj.mj_forward(m, d)
        np.testing.assert_allclose(d.subtree_com[1], samples["com"][i], atol=1e-6)


@pytest.mark.parametrize("key", KEYS)
def test_dynamics_against_mujoco(key):
    pytest.importorskip("casadi", reason="Install requirements-motion.txt")
    p, e = paces(key)
    parts = plan(key, OUT)
    x, f = combined(p, parts["running"], e, parts["sprint"], parts["hurdle"], parts["accelerate"])
    ref = evaluate(p, x, f, np.array([0.14, 1.06, 3.45, 4.3, 5.81, 8.1, 8.9, 12.4]))
    m = vehicle(key)
    d = mj.MjData(m)
    bw = m.body_mass.sum() * G0
    for i, coord in enumerate(ref["coord"]):
        v, a = ref["vel"][i], ref["acc"][i]
        d.qpos[:], d.qvel[:] = ref["q"][i], ref["dq"][i]
        mj.mj_forward(m, d)
        E, D = euler_map(coord[3:6], v[3:6])
        d.qacc[:] = a
        d.qacc[3:6] = E @ a[3:6] + D @ v[3:6]
        result = np.zeros(m.nv)
        mj.mj_rne(m, d, 1, result)
        for j, pt in enumerate(ref["points"][i].reshape(8, 3)):
            foot = m.body("foot_l" if j < 4 else "foot_r")
            mj.mj_applyFT(m, d, -bw * ref["forces"][i, :, j], np.zeros(3), pt, foot.id, result)
        expected = ref["residual"][i]
        moment = Rotation.from_quat(d.qpos[3:7], scalar_first=True).inv().apply(expected[3:] * bw * 8)
        np.testing.assert_allclose(result, np.r_[expected[:3] * bw, moment, ref["tau"][i]], atol=1.0e-5)
        np.testing.assert_allclose(d.subtree_com[1], ref["com"][i], atol=1e-8)


@pytest.mark.parametrize("key", KEYS)
def test_course_convergence(key):
    rows = json.loads((OUT / "checks.json").read_text())[key]
    assert sorted(r["dt_ms"] for r in rows) == [0.125, 0.25, 0.5]
    assert np.ptp([r["travel_m"] for r in rows]) < 0.1
    assert np.ptp([r["hurdle"]["flight_s"] for r in rows]) < 0.01
    for row in rows:
        assert row["passed"] and row["self_contact"]["passed"]
        assert row["rate"]["ratio"] < 1 and row["torque"]["ratio"] < 1
        assert row["min_margin_deg"] > 0 and row["hurdle"]["wall_gap_m"] > 0.15
        jump = row["hurdle"]
        assert jump["catch_knee_deg"] - jump["touchdown_knee_deg"] > 30
        assert 0 < jump["catch_peak_20ms_BW"] <= jump["catch_peak_BW"] <= row["peak_load_BW"]
        assert row["peak_load_20ms_BW"] < 9
        assert row["impulse_error_m_s"] < 0.02
        assert row["hurdle"]["max_ballistic_v_error_m_s"] < 0.015
        assert row["hurdle"]["rise_m"] == pytest.approx(
            row["hurdle"]["launch_vz_m_s"] ** 2 / (2 * G0), abs=0.02
        )
        assert len(row["stances"]) == 16
        for i, s in enumerate(row["stances"]):
            assert s["foot"] == "LR"[i % 2] and s["support_BWs"] > 0.5
            assert s["pad_diagonal_m"] < 0.2 and s["other_BWs"] < 0.1
        for segment, speed in [("run", 10), ("sprint", 16)]:
            assert row[segment]["avg_m_s"] == pytest.approx(speed, abs=0.05)
            assert row[segment]["free_fraction"] > 0.35
            assert row[segment]["knee_range_deg"] > 80
            assert row[segment]["shoulder_range_deg"] > 100
