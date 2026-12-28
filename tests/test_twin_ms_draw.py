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


def test_powered_draw_uses_both_valve_groups_and_settles_before_gate(tmp_path):
    from ambac.twin.ms_powered import case
    from ambac.twin.ms_powered import simulate as powered
    from ambac.twin.ms_rush import EXHAUST_SPEED
    from ambac.twin.ms_rush_plan import BURN_S

    h = hardware(tmp_path)
    ready = h[1][2]
    dt = 0.002
    move = case()
    z, r, event = powered(h, move, dt)
    assert event["state"]["vehicle"] == RACK_PROFILE
    detail = r["overlap"]
    assert r["numerical_pass"] and r["pickup"]["passed"]
    assert r["release_s"] < r["turn_start_s"] < r["ignition_s"] == move.grasp
    assert move.handoff < r["t30_s"] < r["blade_s"] < detail["trim_s"] < r["t60_s"]
    assert r["t60_s"] == pytest.approx(8.40052, abs=0.001)
    assert r["cut_s"] - r["ignition_s"] == pytest.approx(BURN_S)
    k, b, c = (round(t / dt) for t in [move.grasp, detail["trim_s"], r["cut_s"]])
    u = z["u"]
    assert not u[:k, ~ready.aux].any()
    assert (u[k:b, ~ready.aux] > 0.0).all() and u[k:b, ready.aux].any()
    assert not u[b:, ready.aux].any() and not u[c:].any() and not z["tau"][c:].any()
    assert not np.any(u > ready.caps + 1.0e-5)
    assert np.all(u[:, ready.aux].sum(1) <= ready.bank + 1.0e-5)
    assert 0.37 < detail["foot_gap_m"] < 0.38
    assert (detail["main_impulse_Ns"] + detail["aux_impulse_Ns"]) / EXHAUST_SPEED == pytest.approx(
        r["fuel_kg"]
    )
    assert detail["peak_after_grip_deg"] < 0.002
    assert detail["final_cross_m"] < 0.001 and detail["final_cross_speed_m_s"] < 0.0001
    assert r["crossings"][1]["cross_m"] < 0.001 and r["max_cross_m"] > 0.30
    assert 33.0 < r["cut_speed_m_s"] < 34.0
    assert r["balance_J"] < 0.01 and r["balance_Nms"] < 0.01
    np.testing.assert_allclose(z["gimbal"][k:], np.broadcast_to(z["gimbal"][-1], z["gimbal"][k:].shape))


def test_powered_counterfactuals_and_arm_timing():
    from ambac.twin.ms_powered import OUT as active
    from ambac.twin.ms_powered import case

    for change in ({"hip_limit_deg": 9.0}, {"turn_s": 5.0}, {"compensation": 1.1}):
        with pytest.raises(ValueError):
            replace(case(), **change)
    if not (active / "controls.json").exists():
        pytest.skip("Run the concurrent draw study first")
    controls = read(active / "controls.json")
    for i, name in enumerate(("result", "refined")):
        seq = read(OUT / (name + ".json"))
        main = read(active / (name + ".json"))
        collision = controls["final_legs_only"][i]
        assert (
            not collision["strict_pass"] and collision["first_intersection"]["pair"] == "foot_l/shield"
        )
        assert controls["serial_strong"][i]["reason"] == "Infeasible jet demand"
        local = controls["local"][i]
        alternate = controls["hip12"][i]
        assert main["strict_pass"] and local["strict_pass"] and alternate["strict_pass"]
        assert main["config"]["reaction"] == seq["config"]["reaction"]
        assert seq["t60_s"] - main["t60_s"] > 3.98
        assert local["overlap"]["final_cross_speed_m_s"] > 0.11
        assert main["overlap"]["foot_gap_m"] - alternate["overlap"]["foot_gap_m"] > 0.15
        assert 0 < main["t60_s"] - alternate["t60_s"] < 0.01


def test_arm_speed_plateau_has_continuous_derivatives_and_static_ends():
    from ambac.twin.ms_powered import arm_progress, quick

    m = quick()
    d, r = m.turn_s, m.arm_ramp_s
    for x in (-0.04, 0.02, d * 0.5 + 0.04, float("nan")):
        with pytest.raises(ValueError):
            replace(m, arm_ramp_s=x)
    with pytest.raises(ValueError):
        arm_progress(0, d, 0)
    t = np.array([-0.1, 0, r, d / 2, d - r, d, d + 0.1])
    s, v, a = arm_progress(t, d, r)
    np.testing.assert_allclose(s + s[::-1], 1.0, atol=1e-13)
    np.testing.assert_allclose(s[[0, 1, -2, -1]], [0, 0, 1, 1])
    np.testing.assert_allclose(v, np.array([0, 0, 1, 1, 1, 0, 0]) / (d - r), atol=1e-13)
    np.testing.assert_allclose(a, 0.0, atol=1e-13)
    t = np.linspace(-0.04, d + 0.04, 21201)
    s, v, a = arm_progress(t, d, r)
    np.testing.assert_allclose(np.gradient(s, t), v, atol=1e-7)
    np.testing.assert_allclose(np.gradient(v, t), a, atol=5e-4)


def test_draw_settles_before_30_m_without_relaxing_arm_rates(tmp_path):
    from ambac.twin.ms_powered import case, quick
    from ambac.twin.ms_powered import simulate as overlap

    h = hardware(tmp_path)
    m = quick()
    assert m.reaction == case().reaction and m.grasp == case().grasp
    z, r, _ = overlap(h, m, 0.002)
    detail = r["overlap"]
    assert r["numerical_pass"] and r["pickup"]["passed"]
    assert r["ignition_s"] == m.grasp < m.handoff < r["blade_s"] < detail["trim_s"]
    assert 0.11 < r["t30_s"] - detail["trim_s"] < 0.12
    assert r["crossings"][0]["cross_m"] < 0.001 and detail["foot_gap_m"] > 0.30
    assert r["peak_joint_rate_ratio"] < 0.96 and r["peak_torque_ratio"] < 0.42
    assert detail["control_intervals"] == 72 and r["balance_J"] < 0.01
    assert z["lit"][np.searchsorted(z["t"], r["t30_s"])]
    _, over, _ = overlap(h, replace(m, arm_ramp_s=0.0), 0.002)
    assert not over["numerical_pass"] and over["peak_joint_rate_ratio"] > 1.4


def test_near_draw_evidence_separates_mesh_and_rate_tests():
    from ambac.twin.ms_quick import OUT as near

    if not (near / "hip10_5.json").exists():
        pytest.skip("Run the near-gate study first")
    rates = read(near / "rates.json")
    assert len(rates) == 8
    for r in rates:
        assert r["joint"] == "shoulder_pitch_l" and not r["mesh_checked"]
        assert r["numerical_pass"] == (r["name"] != "compressed")
        assert r["ready_in_time"] == (r["name"] == "quick")
    for attempt in read(near / "hip10_5.json")["attempts"]:
        assert not attempt["strict_pass"]
        assert attempt["first_intersection"]["pair"] == "measured/main_l/foot_l"
    for name in ("result", "refined"):
        r = read(near / f"{name}.json")
        assert r["strict_pass"] and r["surface"]["clear"] and r["proxy"]["passed"]
        assert r["t30_s"] > r["overlap"]["trim_s"]
