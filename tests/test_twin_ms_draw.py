"""A surveyed backpack handle transfers mass once at a reachable socket."""

# ruff: noqa: E402
from dataclasses import replace

import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

import mujoco as mj

from ambac.twin.common import D2R
from ambac.twin.condition import assemble
from ambac.twin.ms_draw import OUT, candidate, hardware, path, simulate
from ambac.twin.ms_model import GRIP_PROFILE, RACK_PROFILE
from ambac.twin.ms_saber import SEAT, SLIDE, grip, socket
from ambac.twin.ms_trials import read


def test_radial_bound_and_reachable_socket():
    p = assemble(GRIP_PROFILE).plant
    rack = p.data["rack"]
    test = rack["wrist_locked"]
    witness = np.deg2rad(test["trial_deg"])
    n = np.array(rack["axis"])
    a = np.array(rack["a"])
    length = rack["length_m"]
    radius = np.linalg.norm(np.cross(a - rack["shoulder_m"], n))
    minimum = -rack["palm_m"][2] + rack["upper_m"] * np.cos(127 * D2R)
    assert minimum - radius == pytest.approx(test["shortfall_m"])
    assert minimum > radius + 0.50 and witness[3] > 146 * D2R
    for q, s in [(witness, test["at_fraction"]), (grip(p), SEAT), (grip(p, SEAT + SLIDE), SEAT + SLIDE)]:
        x, axis = socket(q, p)
        np.testing.assert_allclose(x, a + n * (length * s), atol=1e-7)
        np.testing.assert_allclose(axis, -n, atol=1e-7)
    assert grip(p)[3] < 127 * D2R and -19 * D2R < grip(p)[5] < -17 * D2R
    q = p.q.copy()
    q[:6] = grip(p)
    u = path(p, q, np.linspace(0, 1, 501), 1)
    x, axis = socket(u.q, p)
    np.testing.assert_allclose(np.cross(x - a, n), 0, atol=1e-7)
    np.testing.assert_allclose(axis + n, 0, atol=1e-7)
    assert np.min(np.diff(x @ n)) > 0
    for array in (u.dq, u.ddq):
        np.testing.assert_allclose(array[[0, -1]], 0, atol=1e-12)


def test_coincident_grasp_preserves_free_body_inertia(tmp_path):
    trio, models, _, _ = hardware(tmp_path)
    assert [u.mass for u in models[:3]] == pytest.approx([64750, 61750, 61750])
    bases = []
    for craft, rig, held in zip(trio[1:], models[1:3], (False, True), strict=True):
        rack = craft.plant.data["rack"]
        assert rack["held"] is held
        assert len(rack["boxes"]) == 8 and sum(x["mass"] for x in rack["boxes"]) == 250
        assert rack["link"] == ("palm_l" if held else "hull")
        m = rig.m
        d = mj.MjData(m)
        d.qpos[7:] = craft.q
        d.qpos[7:13] = grip(craft.plant)
        mj.mj_forward(m, d)
        assert d.ncon == 0 and m.npair > 0
        M = np.empty((m.nv, m.nv))
        mj.mj_fullM(m, d, M)
        bases.append(M[:6, :6])
    np.testing.assert_allclose(*bases, rtol=0, atol=1e-5)


def test_release_grip_and_burst_are_continuous(tmp_path):
    from ambac.twin.ms_rush import geometry

    m = candidate()
    for change in [{"pull_s": 0}, {"reach_s": 1.01}, {"around_deg": np.inf}]:
        with pytest.raises(ValueError):
            replace(m, **change)
    h = hardware(tmp_path)
    trio, _, drive, _ = h
    z, r, e = simulate(h, m, 0.002)
    assert r["numerical_pass"] and r["pickup"]["passed"]
    assert e["state"]["vehicle"] == RACK_PROFILE
    assert r["pickup"]["slide_m"] == pytest.approx(0.43037258)
    np.testing.assert_allclose(np.diff(z["t"]), 0.002, atol=1e-11)
    for key, at in (("grasped", m.grasp), ("withdrawn", m.handoff), ("lit", r["blade_s"])):
        np.testing.assert_array_equal(z[key], z["t"] >= at - 1e-9)
    assert not z["u"][~z["withdrawn"]].any()
    assert m.handoff < r["blade_s"] < r["ignition_s"] < r["t60_s"] < r["cut_s"]
    assert r["crossings"][1]["time_s"] == pytest.approx(12.387, abs=0.001)
    assert np.linalg.norm(z["velocity"][-1]) > 34
    proxy = geometry((trio[0], trio[2]), drive, z, r, None, rack=trio[1].plant)["proxy"]
    assert proxy["passed"] and proxy["transfer_index"] == round(m.grasp / 0.002)
    z["grasped"][-1] = False
    with pytest.raises(ValueError):
        geometry((trio[0], trio[2]), drive, z, r, None, rack=trio[1].plant)


def test_draw_artifacts_match_live_state():
    from ambac.twin.controller import Request

    if not (OUT / "refined.json").exists():
        pytest.skip("Generate the draw study first")
    for name in ("result", "refined"):
        a = read(OUT / (name + ".json"))
        assert a["strict_pass"] and a["pickup"]["passed"]
        assert a["surface"]["clear"] and a["surface"]["min_hilt_gap_m"] > 0.02
        assert a["surface"]["seat_gap_m"] > 0.35 and a["surface"]["beam_outside_grip_m"] > 1.2
        assert a["peak_torque_ratio"] < 1 and a["peak_joint_rate_ratio"] < 1
    witness = read(OUT / "approach.json")
    assert witness["witness_forearm_cap"] and witness["direct"]["first_wrist_contact_s"] < 4.0
    assert witness["around"]["first_wrist_contact_s"] is None
    state = read(OUT / "final_state.json")
    request = Request.parse({"state": state})
    assert request.craft.plant.profile == GRIP_PROFILE
    assert request.craft.vehicle("native").mass == pytest.approx(61750)
