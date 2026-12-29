"""Check loaded inertia, visual landmarks, the passive brace, and replayed motion."""

# ruff: noqa: E402
import json
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

for dep in ("casadi", "highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-motion.txt")

import casadi as ca
from scipy.spatial.transform import Rotation

from ambac.twin.ms_carrier import CASES, loaded
from ambac.twin.ms_carry import samples
from ambac.twin.ms_carry_plan import bore
from ambac.twin.ms_stride import vehicle

OUT = Path(__file__).resolve().parents[1] / "results/motion/armed"


@pytest.mark.parametrize("case", CASES.values(), ids=CASES)
def test_loaded_measurement(case):
    m = vehicle(case)
    bare = vehicle(case.key)
    assert m.body_mass.sum() == pytest.approx(bare.body_mass.sum() + case.hand_kg + case.shield_kg)
    assert (m.body_inertia[1:] > 0).all()
    assert m.ntendon == int(case.shoulder)
    d = mj.MjData(m)
    u = mj.MjData(bare)
    _, mount = loaded(case)
    # Use measured states with nonzero roll, pitch and yaw. Recompute the
    # counterfactual directly from MuJoCo, independently of the analytic FK.
    data = json.loads((OUT / (case.name + ".json")).read_text())
    assert data["mount"] == mount
    q = np.array(data["q"])[::61]
    com = np.array(data["com"])[::61]
    err, delta, force = samples(case, m, dict(qpos=q, com=com))
    for i, pose in enumerate(q):
        d.qpos[:] = u.qpos[:] = pose
        mj.mj_forward(m, d)
        mj.mj_forward(bare, u)
        np.testing.assert_allclose(com[i], d.subtree_com[1], atol=1e-6)
        np.testing.assert_allclose(delta[i], d.subtree_com[1] - u.subtree_com[1], atol=1e-6)
        R = d.body("fore_r").xmat.reshape(3, 3)
        axis = R @ np.asarray(mount["axis"])[:, 0]
        assert err[i] == pytest.approx(
            np.rad2deg(np.arctan2(np.linalg.norm(axis[1:]), axis[0])), abs=1e-7
        )
        x = np.r_[pose[:3], Rotation.from_quat(pose[3:7], scalar_first=True).as_euler("xyz"), pose[7:]]
        np.testing.assert_allclose(np.asarray(ca.DM(bore(case, x)))[:, 0], axis, atol=1.0e-8)
        if case.shoulder:
            for link, site in [("upper_r", "pad"), ("fore_r", "band")]:
                body = d.body(link)
                point = body.xpos + body.xmat.reshape(3, 3) @ np.array(mount["brace"][site])
                np.testing.assert_allclose(d.site(site).xpos, point, atol=1e-9)
            assert force[i] == pytest.approx(
                max(0, m.tendon_lengthspring[0, 0] - d.ten_length[0]) * m.tendon_stiffness[0]
            )
            assert np.linalg.norm(d.qfrc_passive[:6]) < 1.0e-6
            assert abs(d.qfrc_passive[m.jnt_dofadr[m.joint("elbow_r").id]]) > 10
        else:
            assert force is None
    assert err.max() < 2


@pytest.mark.parametrize("case", CASES.values(), ids=CASES)
def test_forward_results(case):
    rows = json.loads((OUT / (case.name + "-checks.json")).read_text())
    control = json.loads((OUT / (case.name + "-control.json")).read_text())
    assert control["passed"] and control["dt_ms"] == rows[0]["dt_ms"]
    assert control["equipment"]["peak_deg"] > rows[0]["equipment"]["peak_deg"]
    assert sorted(row["dt_ms"] for row in rows) == [0.125, 0.25, 0.5]
    assert not rows[0]["mesh"]["intersections"]
    assert rows[0]["mesh"]["samples"] == 2697
    for row in rows:
        assert row["passed"] and row["self_contact"]["passed"]
        assert row["hurdle"]["wall_gap_m"] > 0
        assert row["torque"]["ratio"] < 1 and row["rate"]["ratio"] < 1
        assert row["run"]["avg_m_s"] == pytest.approx(10, abs=0.2)
        assert row["sprint"]["avg_m_s"] == pytest.approx(16, abs=0.2)
        e = row["equipment"]
        assert e["p95_deg"] < 1 and e["peak_deg"] < 2
        assert e["peak_shift_m"] > 0.05
        if case.shoulder:
            assert e["right_elbow_rom_deg"] < 4
            assert e["brace_kN"][0] > 0
        else:
            assert e["right_elbow_rom_deg"] > 4
