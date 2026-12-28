"""Independent checks on the moving rendezvous, cable clearance and hand loads."""

# ruff: noqa: E402
import json
import os
from dataclasses import replace
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import D2R
from ambac.twin.ms_cargo import GROUPS, MASS, equipment, proxies
from ambac.twin.ms_cargo import OUT as GEAR
from ambac.twin.ms_flex import Span
from ambac.twin.ms_inputs import models_at
from ambac.twin.ms_lines import RoutingError, audit, margin_bound, segment_gap, slack_bound, unroll
from ambac.twin.ms_rendezvous import Moving, body_rates, rotation_boundary
from ambac.twin.ms_tether import stats
from ambac.twin.ms_turn import OUT, parse, simulate, suite
from ambac.twin.ms_turn_stress import LOADS, STATIONS
from ambac.twin.ms_wire_checks import check


def read(path):
    return json.loads(path.read_text())


@pytest.mark.parametrize("kind", ["skew", "parallel", "overlap", "point", "crossing"])
def test_finite_segments_and_a_moving_crossing(kind):
    a, b = np.array([0.0, 0.0, 0.0]), np.array([2.0, 0.0, 0.0])
    c, d, want = {
        "skew": ([1.0, 1.0, 2.0], [1.0, -1.0, 2.0], 2.0),
        "parallel": ([3.0, 0.75, 0.0], [5.0, 0.75, 0.0], 1.25),
        "overlap": ([0.5, 0.0, 0.0], [1.0, 0.0, 0.0], 0.0),
        "point": ([3.0, 0.0, 0.0], [3.0, 0.0, 0.0], 1.0),
        "crossing": ([1.0, -1.0, 0.0], [1.0, 1.0, 0.0], 0.0),
    }[kind]
    c, d = np.array(c), np.array(d)
    for row in ((a, b, c, d), (d, c, b, a), (b, a, c, d)):
        assert segment_gap(*row) == pytest.approx(want)
    # Endpoints at two consecutive instants appear clear. The motion
    # bound must reject the intersection that occurs halfway through.
    C = np.array([[1.0, -1.0, -1.0], [1.0, -1.0, 1.0]])
    D = C + [0.0, 2.0, 0.0]
    A, B = np.tile(a, (2, 1)), np.tile(b, (2, 1))
    np.testing.assert_allclose(segment_gap(A, B, C, D), 1.0)
    assert margin_bound(A, B, C, D, 0.015, 0.015)[0] == pytest.approx(-0.03)


def test_midstep_slack_and_full_winding_are_observable():
    ends = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    assert slack_bound(np.zeros_like(ends), ends, np.ones(2))[0] == pytest.approx(0.5 / np.sqrt(2))
    angle = np.linspace(0.0, 4 * np.pi, 101)
    v = np.column_stack((np.cos(angle), np.sin(angle), np.zeros_like(angle)))
    np.testing.assert_allclose(
        unroll(v[0], v, np.array([0.0, 0.0, 1.0])), np.rad2deg(angle), atol=1.0e-10
    )
    with pytest.raises(ValueError):
        unroll(v[0], v, np.array([1.0, 0.0, 0.0]))


@pytest.mark.parametrize("scale", [0.0, 1.0e-5, 0.006, 0.011, 0.3, 2.0])
def test_so3_derivatives_include_mixed_axis_transport(scale):
    p = scale * np.array([0.3, -0.5, 1.0])
    w = np.array([0.13, -0.135, 0.08])
    alpha = np.array([-0.1, 0.05, 0.3])
    p, v, a = rotation_boundary(p, w, alpha)

    def R(t):
        return Rotation.from_rotvec(p + t * v + 0.5 * t * t * a)

    dt = 1.0e-4
    wm = (R(-dt).inv() * R(0)).as_rotvec() / dt
    wp = (R(0).inv() * R(dt)).as_rotvec() / dt
    w0, a0 = body_rates(p, v, a)
    np.testing.assert_allclose(w0, (wm + wp) * 0.5, atol=1.0e-8)
    np.testing.assert_allclose(a0, (wp - wm) / dt, atol=2.0e-7)


@pytest.mark.parametrize(
    "mission",
    [
        {"first_v": [1.0, 0.0]},
        {"final_a": [1.0, True, 2.0]},
        {"knots": [2.0, 2.0, 3.0]},
        {"stations": [[0.0, 1.0, 2.0]]},
        {"reassign": 1},
        {"assist": None},
        {"guide": "reset"},
        {"left": {"lift": float("nan")}},
        {"right": {"inward": 0.5}},
        {"unknown": "x"},
    ],
)
def test_invalid_job(mission):
    with pytest.raises(ValueError):
        parse(dict(mission=mission))


def test_routing_does_not_clip_or_move_the_requested_points():
    jobs = suite()
    task, cfg = parse(jobs["cross"])
    with pytest.raises(RoutingError) as exc:
        Moving(task, cfg=cfg)
    assert "crossing" in exc.value.plans[0]["problems"]
    bad = simulate(jobs["cross"], 0.01)
    assert bad["strict_pass"] is False and "tracking" not in bad
    sim = Moving(replace(task, reassign=True), cfg=cfg)
    assert sim.plans[-1]["order"] == [1, 0]
    np.testing.assert_allclose([h.route.station for h in sim.hands], sim.goals[::-1])
    assert task.stations == jobs["swap"]["mission"]["stations"]


def test_independent_free_fall_trajectories_intercept_moving_sockets():
    sim = Moving()
    test = sim.path
    dt = 0.0005
    for t in (11.0, 20.1, 23.0, 31.0, 44.0, 62.0):
        x = test(t)
        right = test(t + dt)
        left = test(t - dt)
        np.testing.assert_allclose((right.p - left.p) / 2 / dt, x.v, atol=1.0e-7)
        np.testing.assert_allclose((right.v - left.v) / 2 / dt, x.a, atol=1.0e-7)
        np.testing.assert_allclose((right.w - left.w) / 2 / dt, x.alpha, atol=1.0e-8)
        angle = Rotation.from_matrix(left.R.T @ right.R).as_rotvec()
        np.testing.assert_allclose(angle / 2 / dt, x.w, atol=1.0e-8)
        if t > 35:
            continue
        for h in sim.hands:
            at = h.route.reference_frame
            a, b, c = at(t - dt, left), at(t, x), at(t + dt, right)
            np.testing.assert_allclose((c.p - a.p) / 2 / dt, b.v, atol=1.0e-6)
            np.testing.assert_allclose((c.v - a.v) / 2 / dt, b.a, atol=1.0e-6)
            np.testing.assert_allclose((c.w - a.w) / 2 / dt, b.alpha, atol=1.0e-7)
    assert sim.hands[0].route.end != sim.hands[1].route.end
    assert not np.allclose(sim.hands[0].route.target, sim.hands[1].route.target)


def test_online_controller_reproduces_a_turn_from_rest_and_can_detect_a_twist():
    sim = Moving()
    z = sim.run(until=9.2)
    r = check(sim, z, stats(sim, z))
    assert not r["station_ok"] and r["peak_energy_error_J"] < 0.1
    assert r["peak_P_error_Ns"] < 1.0e-6
    assert np.linalg.norm(z["velocity"][-1]) > 0.01
    with np.load(OUT / "turn" / "flight.npz") as f:
        for key in ("qpos", "pod_l", "pod_r", "velocity"):
            np.testing.assert_allclose(z[key], f[key][: len(z[key])], atol=1.0e-7)
    assert audit(sim, z)[0]["ok"]
    modified = z["pod_l"].copy()
    # Spin a transverse mark around the axial direction. Positions match
    # the original playback but the winding test must still fail.
    spin = Rotation.from_rotvec(np.linspace(0, 2 * np.pi, len(modified))[:, None] * sim.hands[0].axis)
    modified[:, 3:7] = (Rotation.from_quat(modified[:, 3:7], scalar_first=True) * spin).as_quat(
        scalar_first=True
    )
    log, _ = audit(sim, dict(z, pod_l=modified))
    assert "l twist" in log["issues"] and log["sides"]["l"]["max_twist_deg"] > 359.0


def test_release_to_lock_and_subsequent_motion():
    r = read(OUT / "turn" / "result.json")
    assert r["strict_pass"] and r["tracking"]["turn_deg"] == pytest.approx(91.01, abs=0.02)
    g = r["tracking"]
    assert g["hand_separation_deg"] > 45 and g["path_m"] > 67.0
    assert g["min_return_speed_m_s"] > 1.0 and g["min_return_spin_deg_s"] > 0.8
    assert g["spin_during_return_deg"] > 35.0 and g["max_powered_error_deg"] < 0.002
    assert r["loads"]["peak_brake_fraction"] < 1.0
    assert r["peak_energy_error_J"] < 0.05
    with np.load(OUT / "turn" / "flight.npz") as z:
        assert not z["qvel"][:, 6:].any()
        for side in "lr":
            t = z["t"]
            capture = r["hands"][side]["capture_s"]
            assert not z["forces_" + side][t >= g["schedules"][side]["end"] + 0.0001].any()
            assert t[np.argmax(z["caught_" + side])] == pytest.approx(capture)
            assert g["events"][side + "_capture"]["speed_m_s"] > 1.3
            assert not z["collar_" + side][t < capture - 0.0001].any()
            assert np.max(z["guide_deg_" + side]) < 4.0
            assert r["cables"]["sides"][side]["free_slack_s"] == 0.0
        assert np.min(z["cable_clearance"]) > 12.0
        assert g["events"]["stop"]["norm_a_m_s2"] > 0.01
        assert abs(z["pair_deg"]).max() < 4.0
        angle = Rotation.from_quat(z["qpos"][-1, 3:7], scalar_first=True).magnitude() / D2R
        assert angle > 45.0
    assert r["hands"]["l"]["capture_s"] < r["hands"]["r"]["capture_s"] < r["duration_s"]
    for name in ("result", "refined"):
        q = read(OUT / "turn" / (name + ".json"))
        assert q["continuation"]["passed"] and not q["continuation"]["skin"]["hits"]
        assert q["lock"]["post_coast_speed_m_s"] > 1.2 and q["lock"]["post_coast_omega_deg_s"] > 0.83
        assert abs(q["lock"]["projection_work_J"]) < 0.001 and abs(q["lock"]["unrecovered_J"]) < 0.001
        assert q["lock"]["coast_H_error_Nms"] < 1.0e-6


def test_negative_controls_and_two_clock_results():
    rows = read(OUT / "summary.json")
    assert {r["id"] for r in rows} == suite().keys()
    accepted = {r["id"] for r in rows if r["accepted"]}
    assert accepted == {"turn", "fast", "wide", "split", "economy", "short", "swap", "failure"}
    for trial in rows:
        path = OUT / trial["id"]
        assert trial["accepted"] == (path / "coast.npz").is_file()
        for case in ("result", "refined"):
            r = read(path / (case + ".json"))
            assert r["strict_pass"] == trial["accepted"] == ("lock" in r)
            if trial["accepted"]:
                assert r["cables"]["ok"] and r["swept"]["clear"] and not r["skin"]["hits"]
                assert r["swept"]["intervals"] == round(r["duration_s"] / r["step_s"])
                assert r["peak_H_error_Nms"] < 0.005
    assert not read(OUT / "asym/result.json")["station_ok"]
    assert not read(OUT / "feedback/result.json")["tracks"]
    assert read(OUT / "passive/result.json")["status"] == "timeout"
    assert read(OUT / "narrow/result.json")["status"] == "capture rejected"
    assert read(OUT / "cross/result.json")["status"] == "blocked before launch"
    assert read(OUT / "swap/result.json")["plans"][-1]["order"] == [1, 0]
    stress = read(OUT / "stress/summary.json")
    assert len(stress) == len(STATIONS) * len(LOADS)
    assert sum(j["accepted"] for j in stress) == 33
    for name in ("turn", "wide", "economy", "split", "swap"):
        group = [j for j in stress if j["id"] == name]
        assert len(group) == 6 and all(j["accepted"] for j in group)
    assert all(not j["accepted"] for j in stress if j["id"] == "fast")
    assert sum(j["accepted"] for j in stress if j["id"] == "fast_clear") == 3


def test_material_chain_translation_and_quasistatic_transverse_solution():
    # With a uniformly accelerating support, the small-deflection parabola
    # reaches rho * a * (rest length) * (chord length) / (8*T) at midspan.
    L, D, rho, a, T, h = 10.0, 10.02, 1.5, 0.2, 4000.0, 0.005
    m = Span(12, rho, h, 200000, 6500)
    v = np.array([0.01, -0.37, 0.32])
    b = np.array([D, 0, 0])
    m.set_start(v * 0, b, v, v, L, 0.0)
    tension, _ = m.advance(h * v, b + h * v, L)
    np.testing.assert_allclose(m.velocity, np.tile(v, (13, 1)), atol=2.0e-8)
    np.testing.assert_allclose(tension, T, rtol=1.0e-8)
    for i in range(2, 2001):
        off = i * h * v + np.array([0.0, a * ((i - 1) * h) ** 2 * 0.5, 0.0])
        tension, _ = m.advance(off, b + off, L)
    assert off[1] - m.x[6, 1] == pytest.approx(rho * a * L * D / (8 * T), rel=0.002)
    np.testing.assert_allclose(tension, T, rtol=0.0001)
    assert m.residual < 1.0e-5


def test_flexible_bounds_on_both_time_grids():
    rows = read(OUT / "flex/summary.json")
    assert len(rows) == 19
    assert {r["kg_m"] for r in rows} == {0.25, 1.0, 4.0}
    assert all(r["geometry_clear"] and r["monotone"] and r["gap_m"] > 12.0 for r in rows)
    assert max(r["enlargement_mm"] for r in rows) < 7.0
    small = [r for r in rows if r["kg_m"] == 1 and r["id"] == "turn"]
    assert len(small) == 3
    assert np.ptp([r["right_mm"] for r in small]) < 0.004
    with np.load(OUT / "flex/turn_24_1000.npz") as f, np.load(OUT / "turn/flight.npz") as z:
        for k in "lr":
            x = f["nodes_" + k]
            np.testing.assert_allclose(x[:, 0], z["tip_" + k], atol=1.0e-9)
            np.testing.assert_allclose(x[:, -1], z["end_" + k], atol=1.0e-9)
            assert (np.sum(np.diff(x, axis=1) * (x[:, -1:] - x[:, :1]), axis=-1) > 0.0).all()
            assert f["guide_" + k].min() >= 0.0 and f["eye_" + k].min() >= 0.0


@pytest.mark.parametrize("key", list(GROUPS))
def test_observed_mounts_and_rigid_mass_properties(key):
    reg = read(GEAR / key / "registration.json")
    assert set(reg["items"]) == set(GROUPS[key])
    assert reg["load_kg"] == MASS
    for name, entry in reg["items"].items():
        assert entry["root"] == GROUPS[key][name]
        axis = np.array(entry["axis"])
        np.testing.assert_allclose(axis.T @ axis, np.eye(3), atol=1.0e-10)
        roll = Rotation.from_rotvec([0, 0, D2R * entry["wrist_deg"]])
        wrist = np.asarray(reg["wrist_m"])
        np.testing.assert_allclose(wrist + roll.apply(reg["anchor_m"] - wrist), entry["held_m"])
        assert len(entry["samples"]) >= 6
        if name == "chain":
            assert max(entry["span_m"]) > 60 and not entry["rigid"]
            assert "boxes" not in entry and not entry["survey"]["hits"]
            continue
        folder = GEAR / key / name
        model = mj.MjModel.from_xml_path(str(folder / (key + ".xml")))
        assert np.sum(model.body_mass) == pytest.approx(reg["empty_kg"] + MASS)
        assert model.npair > 0 and model.opt.gravity.tolist() == [0.0, 0.0, 0.0]
        assert len(entry["boxes"]) == 6
        assert sum(x["mass"] for x in entry["boxes"]) == pytest.approx(MASS)
        report = read(folder / "result.json")
        for mode in ("loaded", "reuse"):
            with np.load(folder / (mode + ".npz")) as z:
                assert not z["u"].any()
                assert z["t"][-1] == pytest.approx(5.40)
                np.testing.assert_allclose(
                    np.rad2deg(z["qpos"][-1, 11:15]), reg["goal_deg"], atol=0.00001
                )
            for kind in (mode, mode + "_half"):
                r = report[kind]
                assert r["valid"] == r["hold_pass"] == (mode == "loaded")
                assert not r["surface"]["hits"] and r["surface"]["min_gap_m"] > 0.08
                if mode == "loaded":
                    assert r["peak_angle_deg"] < 0.000002
                else:
                    assert r["peak_angle_deg"] > 2.0
        assert report["loaded"]["work_kJ"] == pytest.approx(report["loaded_half"]["work_kJ"], rel=1.0e-4)


@pytest.mark.parametrize("key", list(GROUPS))
def test_local_equipment_registration_round_trip(key):
    archive = os.getenv("AMBAC_MS_ARCHIVE")
    if not archive:
        pytest.skip("Set AMBAC_MS_ARCHIVE to remeasure the supplied handheld objects")
    saved = read(GEAR / key / "registration.json")
    with models_at(archive) as z:
        if saved["member"] not in z.namelist():
            pytest.skip("The original body-only archive lacks the two gear collections")
    reg, items = equipment(Path(archive), key)
    assert reg["sha256"] == saved["sha256"]
    for k, item in items.items():
        ref = saved["items"][k]
        np.testing.assert_allclose(item.meta["samples"], ref["samples"])
        if not ref["rigid"]:
            with pytest.raises(ValueError):
                proxies(item)
            continue
        for a, b in zip(proxies(item), ref["boxes"], strict=True):
            for name in ("mass", "center", "size"):
                np.testing.assert_allclose(a[name], b[name])


def test_in_flight_command_has_continuous_join_and_an_explicit_late_gate():
    from ambac.twin.ms_redirect import Change, Redirect, Splice

    task, cfg = parse(suite()["turn"])
    sim = Moving(task, cfg=cfg)
    command = Change()
    amended = Splice(sim, command)
    a, b = command.activate_s, task.knots[-1]
    for name in ("p", "v", "a", "R", "w", "alpha"):
        np.testing.assert_allclose(getattr(amended(a), name), getattr(sim.path(a), name), atol=1.0e-11)
        np.testing.assert_allclose(
            getattr(amended(b), name), getattr(amended(b + 1.0e-9), name), atol=1.0e-8
        )
    np.testing.assert_allclose(amended(b).v, command.second_v)
    np.testing.assert_allclose(amended(b).w, D2R * np.array(command.final_rate))
    with pytest.raises(ValueError):
        Change(request_s=20.223)
    with pytest.raises(ValueError):
        Change(request_s=22.0, activate_s=21.0)
    sim = Redirect(task, 0.01, cfg, dict(request_s=39.0, activate_s=39.56))
    sim.prepare()
    assert sim.command["status"] == "deferred" and sim.revision is None


def test_post_release_orders_and_frozen_targets():
    from ambac.twin.ms_redirect_study import orders

    folder = OUT / "redirect"
    records = {v["id"]: v for v in read(folder / "summary.json")}
    assert set(records) == set(orders())
    for k, r in records.items():
        assert r["earlier_error"] == 0.0
        if k.startswith("v"):
            assert r["applied_on_both"] and r["change_status"] == "active"
            assert r["achieved"] == r["accepted"]
    assert records["defer"]["accepted"] and not records["defer"]["achieved"]
    assert not records["stale"]["accepted"] and records["stale"]["applied_on_both"]
    for k in ("v1_w1", "v3_w1"):
        r = read(folder / k / "result.json")
        assert r["new_order_pass"] and r["strict_pass"] and r["continuation"]["passed"]
        assert min(r["change"]["delta_cutoff_m"]) > 0.35 and r["change"]["effective_s"] == 20.8
        assert r["tracking"]["min_return_spin_deg_s"] > 0.3
        assert r["tracking"]["min_return_speed_m_s"] > 0.39
    assert records["v3_w1"]["turn_deg"] > 151.0
    with np.load(OUT / "turn/flight.npz") as first, np.load(folder / "v3_w1/flight.npz") as branch:
        for key in ("qpos", "qvel", "pod_l", "pod_r", "vel_l", "vel_r", "line_l", "line_r"):
            np.testing.assert_array_equal(first[key][:2081], branch[key][:2081])
        assert np.linalg.norm(first["velocity"][3200] - branch["velocity"][3200]) > 1.0


def test_loaded_viewer_keeps_per_hand_registration_and_planned_times():
    for fname in ("skin_private", "skin_checks"):
        records = read(OUT / (fname + ".json"))
        assert len(records) >= 150
        assert all(r["ok"] == "true" for r in records)
        assert sum(int(r["gearCount"]) > 0 for r in records) >= 35
        assert max(float(r["handPeak"]) for r in records) < 0.000002
        assert max(float(r["gearPeak"]) for r in records) < 0.00002
        assert max(float(r["gripError"]) for r in records) < 0.00002
        assert any(r["scene"] == "new_order" for r in records)
        assert {
            "via_second_extension",
            "margin_second_extension",
            "margin锁合",
            "reserve_metric_bend",
            "reserve_metric_drive",
            "reserve_metric_force",
        } <= {r["scene"] for r in records}


def test_volume_and_mass_changes_do_not_leak_into_bare_models():
    rows = read(GEAR / "mass/summary.json")
    assert len(rows) == 12 and {r["mass_kg"] for r in rows} == {1200.0, 1800.0}
    for r in rows:
        assert r["model_kg"] == MASS and r["rematched"] and not r["stale"]
        assert 0.4 < r["stale_deg"] < 0.91 and r["min_gap_m"] > 0.08
        assert r["stale_deg"] == pytest.approx(r["stale_half_deg"], abs=0.000002)
        assert max(r["corrected_deg"], r["corrected_half_deg"]) < 0.000002


def test_steering_preference_does_not_reset_driven_actuators():
    from ambac.twin.flight import PERIOD
    from ambac.twin.ms_redirect import Change, Redirect

    task, cfg = parse(suite()["turn"])
    with pytest.raises(ValueError):
        Change(turn_spread=True)
    with pytest.raises(ValueError):
        Redirect(task, 0.01, cfg, dict(turn_spread=cfg.gimbal + 0.1))
    sim = Moving(task, cfg=cfg)
    for h in sim.hands:
        jet = h.jet
        jet.allocate(force=jet.n * 16000.0, moment=np.zeros(3), distance=22)
        start, end, levels = [x.copy() for x in (jet.start, jet.end, jet.levels)]
        before = jet.axes(1.0)
        assert np.max(levels) > 0
        jet.set_spread(28)
        for previous, actual in zip((start, end, levels), (jet.start, jet.end, jet.levels), strict=True):
            np.testing.assert_array_equal(previous, actual)
        with pytest.raises(ValueError):
            jet.set_spread(cfg.gimbal + 1)
        jet.allocate()
        np.testing.assert_array_equal(before, jet.axes(0.0))
        cos = np.sum(before * jet.axes(1.0), axis=1)
        assert np.all(cos >= np.cos(PERIOD * cfg.slew * D2R))


def test_retimed_predeflection_preserves_the_prefix_and_passes_both_clocks():
    from ambac.twin.ms_redirect_study import orders
    from ambac.twin.ms_turn_stress import CHANGED

    base = {r["id"]: r for r in read(OUT / "redirect/summary.json")}
    tuned = {r["id"]: r for r in read(OUT / "retune/summary.json")}
    assert len(tuned) == 18 and set(tuned) == set(orders(retune=True))
    assert {k for k in tuned if not base[k]["achieved"]} == set(CHANGED)
    for k, r in tuned.items():
        assert r["earlier_error"] == 0.0
        assert r["effective_s"] == 20.8 and r["applied_on_both"] and r["achieved"]
        assert r["step5"] and r["step10"]
        assert 0.65 < r["total_fuel_kg"] - base[k]["total_fuel_kg"] < 0.90
        assert r["duration_s"] == pytest.approx(base[k]["duration_s"])
        for label in ("result", "refined"):
            check = read(OUT / "retune" / k / (label + ".json"))
            assert check["change"]["order"]["turn_spread"] == 28
            assert check["new_order_pass"] and check["strict_pass"] and not check["skin"]["hits"]
    with np.load(OUT / "turn/flight.npz") as first, np.load(OUT / "retune/v4_w1/flight.npz") as branch:
        for key in (
            "qpos",
            "qvel",
            "pod_l",
            "pod_r",
            "vel_l",
            "vel_r",
            "line_l",
            "line_r",
            "speed_l",
            "speed_r",
        ):
            np.testing.assert_array_equal(first[key][:2081], branch[key][:2081])
    rows = read(OUT / "retune/stress/summary.json")
    assert len(rows) == 18 and all(r["step5"] and r["step10"] and r["accepted"] for r in rows)
    assert {(r["id"], r["case"]) for r in rows} == {(k, m) for k in CHANGED for m in LOADS}


def test_custom_rejection_never_inherits_a_previous_lock(tmp_path):
    from ambac.twin.ms_turn import one

    root = tmp_path / "custom"
    (root / "next").mkdir(parents=True)
    for artifact in ("input.json", "coast.npz", "flight.npz", "next/flight.npz", "resume.json"):
        (root / artifact).write_bytes(b"dummy")
    one(("custom", suite()["cross"], None, tmp_path, True))
    assert {p.name for p in root.rglob("*") if p.is_file()} == {
        "input.json",
        "result.json",
        "refined.json",
    }
    for label in ("result", "refined"):
        r = read(root / (label + ".json"))
        assert not r["route_ok"] and r["strict_pass"] is False and "lock" not in r


def test_frozen_policy_on_an_independent_velocity_sphere():
    from ambac.twin.ms_heading import COUNT, RATE, SPEED, cases

    rows = read(OUT / "heading/summary.json")
    assert len(rows) == 2 * COUNT
    observations = {(a["id"], a["mode"]): a for a in rows}
    assert len(observations) == len(rows)
    for key, mode, job in cases():
        path = OUT / "heading" / key / mode
        assert read(path / "input.json") == json.loads(json.dumps(job))
        change = job["change"]
        np.testing.assert_allclose(np.linalg.norm(change["second_v"]), SPEED)
        assert tuple(change["final_rate"]) == RATE
        a = observations[key, mode]
        b = observations[key, "fixed"]
        assert a["achieved"] == a["accepted"] == (a["step10"] and a["step5"])
        assert a["cables_both"] and a["clearance_both"] > 12.0 and a["tracks"]
        assert tuple(a[n] for n in ("vx", "vy", "vz")) == change["second_v"]
        if mode == "temporary":
            assert a["achieved"] and a["duration_s"] == pytest.approx(62.68)
            assert 0.60 < a["total_fuel_kg"] - b["total_fuel_kg"] < 0.97
        for label in ("result", "refined"):
            r = read(path / (label + ".json"))
            assert r["new_order_pass"] == a["achieved"] and r["change_applied"]
            assert r["cables"]["ok"] and r["swept"]["clear"]
    assert sum(r["vz"] < 0 for r in rows) == COUNT
    assert [(r["id"], r["mode"]) for r in rows if not r["achieved"]] == [("h06", "fixed")]
    assert min(r["turn_deg"] for r in rows) < 19 and max(r["turn_deg"] for r in rows) > 158


def test_allowing_a_plume_edge_keeps_the_physical_interlocks_and_debits_the_next_flight():
    from ambac.twin.ms_turn import permits_edge
    from ambac.twin.ms_turn_edge import gates

    with pytest.raises(ValueError):
        parse({"plume": "none"})
    rows = read(OUT / "edge/summary.json")
    assert len(rows) == 60
    assert sum(a["strict"] for a in rows if a["case"] == "nominal") == 8
    assert sum(a["brief"] for a in rows if a["case"] == "nominal") == 9
    assert sum(a["brief"] for a in rows if a["case"] != "nominal") == 42
    assert sum(a["rerun"] for a in rows) == 10
    for row in rows:
        k, case = row["id"], row["case"]
        if not row["rerun"]:
            assert row["brief"] == row["strict"]
            continue
        previous = OUT / k if case == "nominal" else OUT / "stress" / k / case
        folder = OUT / "edge" / k / case
        for label in ("result.json", "refined.json"):
            a = read(previous / label)
            b = read(folder / label)
            assert gates(a) and b["brief_pass"] and row["brief"] and not row["strict"]
            assert b["skin"] == a["skin"] and a["strict_pass"] == b["strict_pass"]
            assert b["lock"]["coast_H_error_Nms"] < 1.0e-6
            exposure = b["skin"]["exposure"]
            used = b["lock"]["after_unlock"]["state"]["plume_used"]
            assert 0 < used["jet_s"] < 0.021 and 0 < used["full_s"] < 3.0e-5
            assert used == {k: exposure[k] for k in used}
            assert used == b["lock"]["at_lock"]["plume_used"]
            if case == "nominal":
                assert b["continuation"]["passed"] and not b["continuation"]["skin"]["hits"]
                if label == "result.json":
                    assert read(folder / "next/next_state.json")["plume_used"] == used
    assert not permits_edge(read(OUT / "narrow/result.json")["skin"])
    assert not permits_edge(read(OUT / "heading/h06/fixed/result.json")["skin"])
    assert not gates(read(OUT / "passive/result.json"))


def test_line_properties_are_in_each_replayable_input():
    from ambac.twin.ms_turn_stress import CHANGED

    for d, keys in [("stress", STATIONS), ("retune/stress", CHANGED)]:
        for k in keys:
            for label, (l, r, _) in LOADS.items():
                folder = OUT / d / k / label
                job = read(folder / "input.json")
                assert job["line_scale"] == dict(l=list(l), r=list(r))
                _, cfg = parse(job)
                a = read(folder / "result.json")
                assert cfg.centering == a["config"]["centering"]
                for code, (ks, cs) in job["line_scale"].items():
                    assert a["line_properties"][code] == dict(
                        k_N_m=cfg.stiffness * ks, c_Ns_m=cfg.damping * cs
                    )
    for bad in (None, {"l": [1, 1]}, {"l": [True, 1], "r": [1, 1]}, {"l": [-1, 1], "r": [1, 1]}):
        with pytest.raises(ValueError):
            parse({"line_scale": bad})


@pytest.mark.parametrize("activate", [22.4, 24.8, 26.8, 28.8, 30.8])
def test_powered_return_replan_preserves_all_six_boundary_quantities(activate):
    from ambac.twin.ms_redirect import Redirect

    task, cfg = parse(suite()["turn"])
    change = dict(request_s=round(activate - 0.56, 2), activate_s=activate)
    sim = Redirect(task, 0.01, cfg, change)
    sim.prepare()
    assert sim.command["status"] == "prepared"
    assert sim.command["returning"] == (["r"] if activate == 22.4 else ["l", "r"])
    after, amended = sim.revision

    def check_match(a, b):
        for name in ("p", "v", "a", "R", "w", "alpha"):
            np.testing.assert_allclose(getattr(a, name), getattr(b, name), atol=1.0e-10, rtol=1.0e-10)

    for t in (20.2, 22.2, 22.6, 24.5, activate):
        if t > activate:
            continue
        old = sim.path(t)
        new = after(t)
        check_match(old, new)
        for h, guide in zip(sim.hands, amended, strict=True):
            check_match(h.route.reference_frame(t, old), guide.reference_frame(t, new))
    for h, guide in zip(sim.hands, amended, strict=True):
        assert np.linalg.norm(h.route.target - guide.target) > 0.35
        assert h.route.end == guide.end


def test_deferred_deadline_cannot_leak_into_ballistic_flight():
    from ambac.twin.ms_redirect import Change, Redirect

    task, cfg = parse(suite()["turn"])
    for bad in [True, "36", 20.8, 0.0, 35.99, float("nan"), float("inf")]:
        with pytest.raises(ValueError):
            Change(finish_s=bad)
    sim = Redirect(task, 0.01, cfg, dict(request_s=26.24, activate_s=26.8, finish_s=36.64))
    sim.prepare()
    assert sim.command["status"] == "deferred" and sim.revision is None
    sim = Redirect(task, 0.01, cfg, dict(request_s=31.44, activate_s=32.0, finish_s=36.0))
    sim.prepare()
    assert sim.command["status"] == "deferred" and sim.revision is None


def test_extra_manoeuvre_time_preserves_the_requested_goal_and_valve_cutoffs():
    from ambac.twin.ms_inbound import orders
    from ambac.twin.ms_redirect import Redirect

    original = orders()
    for key, job in orders("extended").items():
        before = original[key]
        assert job["change"] == dict(before["change"], finish_s=36.0)
        if not key.endswith("268"):
            continue
        task, cfg = parse(job)
        initial = Redirect(task, 0.01, cfg, before["change"])
        initial.prepare()
        delayed = Redirect(task, 0.01, cfg, job["change"])
        delayed.prepare()
        a, ha = initial.revision
        b, hb = delayed.revision
        assert a.end == 32 and b.end == 36
        for name in ("v", "w", "a", "R", "alpha"):
            np.testing.assert_allclose(getattr(a(32), name), getattr(b(36), name), atol=1.0e-10)
        for i, j in zip(ha, hb, strict=True):
            assert i.end == j.end and i.retract == j.retract
            assert i.intercept == j.intercept


@pytest.mark.parametrize(
    ("group", "count"), [("inbound", 4), ("extended", 3), ("bridge", 9), ("reserve", 15)]
)
def test_moving_deadline_trials(group, count):
    from ambac.twin.ms_inbound import orders

    jobs = orders(group)
    path = OUT / group
    rows = read(path / "summary.json")
    assert {r["id"] for r in rows} == jobs.keys()
    assert sum(r["achieved"] for r in rows) == count
    assert len([r for r in rows if r["updated"]]) == 15
    for r in rows:
        name = r["id"]
        folder = path / name
        assert read(folder / "input.json") == json.loads(json.dumps(jobs[name]))
        assert r["earlier_error"] == 0.0
        assert r["achieved"] == r["accepted"] == (r["step10"] and r["step5"])
        assert r["updated"] or not r["achieved"]
        if r["effective_s"] > 24:
            assert r["left_reel_m_s"] < -0.4 and r["right_reel_m_s"] < -0.2
        for k in ("result", "refined"):
            d = read(folder / (k + ".json"))
            assert d["tracking"]["keys_s"] == [19.2, jobs[name]["change"].get("finish_s", 32.0)]
            assert d["change_applied"] and d["change"]["status"] == "active"
            assert d["change"]["returning"] == (["r"] if name.endswith("224") else ["l", "r"])
            assert d["new_order_pass"] == r["achieved"]
            assert ("lock" in d) == r["achieved"]
            if r["achieved"]:
                assert d["swept"]["clear"] and d["cables"]["ok"] and not d["skin"]["hits"]
                assert d["duration_s"] == pytest.approx(r["duration_s"], abs=0.04)


@pytest.mark.parametrize("case", ["large_224", "large_248", "medium_268", "small_288"])
def test_inertial_handoff_is_smooth_at_both_joins(case):
    from ambac.twin.ms_inbound import orders
    from ambac.twin.ms_redirect import Change, Redirect

    job = orders("bridge")[case]
    task, cfg = parse(job)
    for invalid in (False, "1", float("inf"), float("nan"), -1):
        with pytest.raises(ValueError):
            Change(settle_s=invalid)
    with pytest.raises(ValueError):
        Change(settle_s=1.0, update_hands=False)
    sim = Redirect(task, 0.01, cfg, dict(job["change"], settle_s=17.0))
    sim.prepare()
    assert sim.command["status"] == "deferred" and sim.revision is None
    sim = Redirect(task, 0.01, cfg, job["change"])
    sim.prepare()
    path, routes = sim.revision
    other = Redirect(task, 0.01, cfg, orders()[case]["change"])
    other.prepare()
    _, original = other.revision
    for revised, standard in zip(routes, original, strict=True):
        bridge = revised.bridge
        assert bridge.begin == max(standard.retract, path.begin)
        assert bridge.end == pytest.approx(standard.end - 2.8)
        for t in (bridge.begin, bridge.end):
            actual, expected = bridge(t), standard.reference_frame(t, path(t))
            for name in ("p", "v", "a", "R", "w", "alpha"):
                np.testing.assert_allclose(
                    getattr(actual, name), getattr(expected, name), atol=2e-10, rtol=1e-10
                )
        mid = 0.5 * (bridge.begin + bridge.end)
        now = revised.reference_frame(mid, path(mid))
        np.testing.assert_array_equal(now.p, bridge(mid).p)
        assert np.linalg.norm(now.p - standard.reference_frame(mid, path(mid)).p) > 0.005
        np.testing.assert_array_equal(revised.target, standard.target)


def test_late_release_changes_the_plan_but_cannot_modify_past_states_or_valves():
    from ambac.twin.ms_inbound import orders
    from ambac.twin.ms_redirect import Change, Redirect

    for bad in (-1.0, 0.1, True, float("inf"), "4"):
        with pytest.raises(ValueError):
            Change(delay_s=bad)
    with pytest.raises(ValueError):
        Change(delay_s=2.0, update_hands=False)
    job = orders("reserve")["large_308"]
    task, cfg = parse(job)
    sim = Redirect(task, 0.01, cfg, job["change"])
    sim.prepare()
    _, after = sim.revision
    assert sim.command["new_cutoff_s"] == pytest.approx({"l": 46.4, "r": 48.0})
    for hand, plan in zip(sim.hands, after, strict=True):
        assert plan.end - hand.route.end == pytest.approx(9.8)
        assert plan.intercept - hand.route.intercept == pytest.approx(9.8)
        assert plan.retract == hand.route.retract
    root = OUT / "reserve/large_308"
    with np.load(root / "flight.npz") as z, np.load(OUT / "turn/flight.npz") as base:
        n = 3080
        np.testing.assert_allclose(z["t"][n], 30.8)
        for field in (
            "u",
            "forces_l",
            "forces_r",
            "gimbal",
            "axes_l",
            "axes_r",
            "speed_l",
            "speed_r",
            "tension_l",
            "tension_r",
            "qpos",
            "qvel",
            "pod_l",
            "pod_r",
            "vel_l",
            "vel_r",
        ):
            np.testing.assert_array_equal(z[field][:n], base[field][:n])
        i, j = 3680, 4263
        assert z["line_l"][j] - z["line_l"][i] == pytest.approx(1.310605, abs=1.0e-5)
        assert z["speed_l"][i:j].min() > 0 and z["speed_r"][i:j].max() < 0
        for side, cut in (("l", 4640), ("r", 4800)):
            assert z["tension_" + side][i:j].min() > 12000
            assert z["forces_" + side][cut:].max() == 0
    for step in ("result", "refined"):
        d = read(root / (step + ".json"))
        assert d["continuation"]["passed"] and d["new_order_pass"]
        assert d["tracking"]["min_return_speed_m_s"] > 0.7
        assert d["tracking"]["min_return_spin_deg_s"] > 0.02


def test_waypoint_redirect_keeps_carrier_target_but_restores_the_two_standoffs():
    from ambac.twin.ms_heading import VIA, cases
    from ambac.twin.ms_redirect import Change, Redirect

    for bad in (
        {"via_s": 38.8},
        {"via": VIA},
        {"via_s": 38.81, "via": VIA},
        {"via_s": False, "via": VIA},
        {"via_s": 38.8, "via": [[1, 2], [2, 0, 1]]},
        {"via_s": 38.8, "via": [[True, 0, 1], [1, 0, 0]]},
        {"via_s": 38.8, "via": VIA, "update_hands": False},
        {"via_s": 38.8, "via": VIA, "settle_s": 1.0},
    ):
        with pytest.raises(ValueError):
            Change(**bad)
    timed, via = list(cases("paired"))[:2]
    u, v = timed[2], via[2]
    task, cfg = parse(u)
    sim = Redirect(task, 0.01, cfg, dict(v["change"], via_s=52.8))
    sim.prepare()
    assert sim.revision is None and sim.command["status"] == "deferred"
    comparisons = []
    for job in (u, v):
        sim = Redirect(task, 0.01, cfg, job["change"])
        sim.prepare()
        comparisons.append(sim.revision)
    ((reference, straight), (path, routes)) = comparisons
    for t in (0.0, 26.0, 30.8, 33.0, 38.8, 43.6, 52.8, 78.88):
        for key in ("p", "v", "a", "R", "w", "alpha"):
            np.testing.assert_array_equal(getattr(path(t), key), getattr(reference(t), key))
    for plan, plain, target in zip(routes, straight, VIA, strict=True):
        assert plan.end == plain.end
        np.testing.assert_array_equal(plan.target, plain.target)
        t = v["change"]["via_s"]
        a = path(t)
        actual = plan.reference_frame(t, a)
        xyz = plan.arm + plan.basis @ target
        desired = a.carry(xyz, np.zeros(3), np.zeros(3))
        for measured, goal in zip((actual.p, actual.v, actual.a), desired, strict=True):
            np.testing.assert_allclose(measured, goal, atol=1.0e-10)
        assert np.linalg.norm(actual.p - plain.reference_frame(t, a).p) > 3.0


def test_continuous_bezier_envelope_and_rotating_eye_bound():
    from scipy.interpolate import BPoly

    from ambac.twin.ms_heading import cases
    from ambac.twin.ms_lines import split_bezier
    from ambac.twin.ms_turn_guard import plant

    p = np.random.default_rng(42).normal(size=(6, 3))
    a, b = split_bezier(p)
    t = np.linspace(2.0, 10.0, 471)
    np.testing.assert_allclose(
        BPoly(np.stack([a, b], axis=1), [2.0, 6.0, 10.0])(t),
        BPoly(p[:, None], [2.0, 10.0])(t),
        atol=2e-15,
    )
    sim = plant(next(cases("margin"))[2])
    sim.prepare()
    assert sim.screen["ok"]
    path, plans = sim.revision
    for h, g in zip(sim.hands, plans, strict=True):
        bounds = sim.screen["sides"][h.side]
        ts = np.linspace(path.begin, g.end, 4097)
        Q = Rotation.from_matrix(h.mount) * Rotation.from_rotvec(g.correction[0](ts))
        positions = g.inbound[0](ts) + Q.apply(h.eye)
        d = positions - h.guide
        lens = np.linalg.norm(d, axis=1)
        unit = d / lens[:, None]
        guide_angle = np.arccos(np.clip(unit @ h.direction, -1.0, 1.0)) / D2R
        eye_angle = np.arccos(np.clip((unit * Q.apply(h.axis)).sum(axis=1), -1.0, 1.0)) / D2R
        assert 0 < guide_angle.max() <= bounds["max_guide_deg"] <= 20.0
        assert 0 < eye_angle.max() <= bounds["max_eye_deg"] <= 20.0
        assert lens.max() <= bounds["max_length_m"] <= 36.0
        y = positions[:, 1] * (1 if h.side == "l" else -1)
        assert y.min() >= bounds["min_median_m"] >= 0.5


@pytest.mark.parametrize("name", ["cross", "bend", "reach"])
def test_waypoint_guard_rejects_a_dangerous_path_and_keeps_the_previous_flight(name):
    from ambac.twin.ms_turn_guard import negatives, plant, sample

    job = negatives()[name]
    sim = plant(job)
    sim.prepare()
    assert sim.command["status"] == "deferred" and sim.revision is None
    assert not sim.command["blocked_reference"]["ok"]
    witness = sample(job)
    if name == "cross":
        assert witness["target_gap_axis_m"] < 1e-10
    elif name == "bend":
        assert witness["target_guide_deg"] < 16 < 20 < witness["max_guide_deg"]
        assert job["change"]["activate_s"] < witness["peak_s"] < job["change"]["via_s"]
    else:
        assert witness["target_length_m"] > 36
    path = OUT / "via/guard" / name
    assert read(path / "input.json") == json.loads(json.dumps(job))
    for label in ("result.json", "refined.json"):
        r = read(path / label)
        assert r["strict_pass"] and r["cables"]["ok"] and r["swept"]["clear"]
        assert not r["new_order_pass"] and not r["change_applied"]
        assert r["change"]["blocked_reference"] == sim.screen
        assert r["duration_s"] == pytest.approx(62.68)
    with np.load(path / "flight.npz") as z, np.load(OUT / "turn/flight.npz") as standard:
        assert set(z.files) == set(standard.files)
        for field in z:
            np.testing.assert_array_equal(z[field], standard[field])


def test_waypoint_guard_accepts_the_three_frozen_heading_grids():
    from ambac.twin.ms_heading import cases

    rows = read(OUT / "via/guard/bounds.json")
    assert len(rows) == 160
    assert {(r["group"], r["id"]) for r in rows} == {
        (g, k) for g in ("paired", "check", "margin") for k, m, _ in cases(g) if m == "via"
    }
    for r in rows:
        assert r["certified"] and r["pieces"] >= 4
        assert r["max_length_m"] < 36 and r["min_median_m"] >= 0.5
        assert max(r["max_guide_deg"], r["max_eye_deg"]) <= 20


def test_saved_late_flight_disturbances_and_flexible_cable_audit():
    perturbation = read(OUT / "reserve/stress/summary.json")
    assert len(perturbation) == 18
    assert all(
        r["accepted"] and r["step5"] and r["step10"] and r["peak_entry_mm"] < 45 for r in perturbation
    )
    rows = read(OUT / "reserve/flex/summary.json")
    assert len(rows) == 13
    assert all(r["geometry_clear"] and 0 < max(r["left_mm"], r["right_mm"]) < 12 for r in rows)


def test_wire_playback_deltas_preserve_each_rounded_nozzle_and_direction():
    from copy import deepcopy

    from ambac.twin.ms_view import encode_wire_frames

    raw = {
        "u": [[0.00000001, 0.0, 42.3], [12.0, 0.0, 0.11111111], [0.0, -1.0, 0.11111111]],
        "lip": [
            [[0.0, 0.0, 1.0], [-0.78, 0.01, 0.74]],
            [[0.0, 0.3, -0.2], [0.0, 0.1, 0.9]],
            [[0.0, 1.0, 0.0], [0.3, 0.3, 0.0]],
        ],
        "gimbal": [[[0.1, 0.2, 0.3]], [[0.3, 0.2, 0.1]], [[0.1, 0.2, 0.3]]],
    }
    latest = {k: {"one": deepcopy(raw)} for k in ("turn", "tether")}
    data = {"craft": {"zeong": {"latest": latest}}}
    encode_wire_frames(data)
    for value in latest.values():
        for k, v in value["one"].items():
            decoded = np.cumsum(v, axis=0, dtype=np.float64) / 1.0e8
            np.testing.assert_array_equal(decoded.reshape(np.shape(raw[k])), raw[k])
    raw["u"][0][0] = 1.0e-10
    latest["tether"]["one"] = raw
    with pytest.raises(ValueError, match="precision"):
        encode_wire_frames(data)


def test_inbound_spheres_use_matching_commands_and_only_the_last_grid_is_new():
    from ambac.twin.ms_heading import COUNT, RATE, SPEED, VIA, cases

    def inputs(group, mode):
        return {key: job for key, label, job in cases(group) if mode == label}

    first = inputs("early", "temporary")
    quick = inputs("late", "reserve")
    plain = inputs("paired", "timed")
    paired = inputs("paired", "via")
    rotated = inputs("check", "via")
    delayed = inputs("margin", "via")
    long_plain = inputs("direct", "direct")
    assert len(first) == COUNT == 32
    assert (
        first.keys()
        == quick.keys()
        == plain.keys()
        == paired.keys()
        == rotated.keys()
        == long_plain.keys()
    )
    assert len(delayed) == 3 * COUNT
    assert len({c["change"]["second_v"] for c in delayed.values()}) == len(delayed)
    with pytest.raises(ValueError):
        list(cases("bad"))
    for key, seed in first.items():
        seed_v = seed["change"]["second_v"]
        assert seed_v == quick[key]["change"]["second_v"]
        x, y, z = seed_v
        assert paired[key]["change"]["second_v"] == seed_v
        assert rotated[key]["change"]["second_v"] == (y, z, x)
        for aim, target in (("h", seed_v), ("r", (y, z, x)), ("u", (z, x, y))):
            order = delayed[aim + key[1:]]["change"]
            assert order["second_v"] == target
            assert order["turn_spread"] == 28.0 and order["final_rate"] == RATE
            assert order["request_s"] == 30.24 and order["activate_s"] == 30.8 and order["via_s"] == 38.8
            assert order["finish_s"] == 50.8 and order["delay_s"] == 20.2
            assert np.linalg.norm(target) == pytest.approx(SPEED)
        for a, b in [(plain[key], paired[key]), (long_plain[key], delayed[key])]:
            assert a["change"] == {k: v for k, v in b["change"].items() if k not in ("via", "via_s")}
            assert b == dict(a, change=dict(a["change"], via=VIA, via_s=38.8))
    assert (
        len(
            {
                tuple(c["change"]["second_v"])
                for c in [*first.values(), *rotated.values(), *delayed.values()]
            }
        )
        == 96
    )


@pytest.mark.parametrize("group", ["late", "paired", "check", "margin", "direct"])
def test_replanned_heading_studies_distinguish_capture_from_an_accepted_new_order(group):
    from ambac.twin.ms_heading import GROUPS as headings
    from ambac.twin.ms_heading import cases
    from ambac.twin.ms_turn_edge import gates

    folder = OUT / headings[group]
    rows = read(folder / "summary.json")
    data = {(r["id"], r["mode"]): r for r in rows}
    inputs = list(cases(group))
    assert len(rows) == len(data) == len(inputs)
    for key, mode, job in inputs:
        path = folder / key / mode
        assert read(path / "input.json") == json.loads(json.dumps(job))
        r = data[key, mode]
        pair = [read(path / name) for name in ("result.json", "refined.json")]
        assert all(x["change_applied"] for x in pair)
        assert r["achieved"] == r["accepted"] == all(d["new_order_pass"] for d in pair)
        assert r["captured_both"] == all("capture_s" in h for d in pair for h in d["hands"].values())
        assert r["ready_both"] == all(d["status"] == "ready" for d in pair)
        assert r["cables_both"] == all(d["cables"]["ok"] and d["swept"]["clear"] for d in pair)
        assert r["brief_eligible_both"] == all(gates(d) for d in pair)
        for dst, src in [
            ("max_jet_s", "jet_s"),
            ("max_full_s", "full_s"),
            ("max_fraction", "peak_fraction"),
        ]:
            assert r[dst] == max(d["skin"]["exposure"][src] for d in pair)
        if r["achieved"]:
            assert r["cables_both"] and r["ready_both"] and r["captured_both"]
            assert (
                r["clearance_both"] >= 1.0 and r["peak_braid_deg"] <= 90.0 and r["peak_bend_deg"] <= 20
            )
            assert r["worst_entry_mm"] <= 45 and r["peak_tension_N"] <= 24000.0
            assert not r["plume_or_contact"] and r["brief_eligible_both"]
            assert all("lock" in d for d in pair)
        if mode == "via":
            assert r["via_error_m"] == max(max(d["change"]["via_error_m"]) for d in pair)
            assert r["cables_both"] and r["captured_both"] and r["ready_both"]
            assert r["achieved"] == (r["via_error_m"] <= 0.10)
        else:
            assert r["via_error_m"] is None
    if group == "late":
        assert sum(r["achieved"] for r in rows) == 1
    if group == "paired":
        plain = [r for r in rows if r["mode"] == "timed"]
        assert sum(r["captured_both"] for r in plain) == 10
        assert sum(r["achieved"] for r in plain) == 2
        assert sum(r["achieved"] for r in rows if r["mode"] == "via") == 16
        assert all(
            r["max_jet_s"] > 0.12 and not r["brief_eligible_both"]
            for r in plain
            if r["captured_both"] and not r["achieved"]
        )
    if group == "check":
        assert sum(r["achieved"] for r in rows) == 17
    if group == "direct":
        assert all(r["ready_both"] and r["captured_both"] and r["cables_both"] for r in rows)
        assert not any(r["achieved"] or r["brief_eligible_both"] for r in rows)
        assert all(
            r["plume_or_contact"] and r["max_jet_s"] > 2.8 and "hand/l" in r["contact"] for r in rows
        )
    if group == "margin":
        assert len(rows) == 96
        assert all(r["achieved"] and r["via_error_m"] < 0.001 for r in rows)
        assert all(
            r["duration_s"] == pytest.approx(82.88) and r["half_time_s"] == pytest.approx(82.88)
            for r in rows
        )
        assert max(r["worst_entry_mm"] for r in rows) < 5.73
        assert max(abs(r["total_fuel_kg"] - r["half_fuel_kg"]) for r in rows) < 2.0e-5


@pytest.mark.parametrize("case", ["via/h01/via", "via/margin/u01/via"])
def test_flexible_reextension_matches_the_moving_boundaries_during_winch_reversal(case):
    folder = OUT / "via/flex"
    stem = case.replace("/", "_") + "_24_1000"
    r = read(folder / (stem + ".json"))
    raw = read(OUT / case / "result.json")
    order = raw["change"]["order"]
    assert r["monotone"] and r["geometry_clear"] and r["gap_m"] > 12
    assert r["sampled_bend_bound_deg"] < 4.0
    with np.load(folder / (stem + ".npz")) as f, np.load(OUT / case / "flight.npz") as z:
        np.testing.assert_array_equal(f["t"], z["t"])
        selected = (f["t"] >= order["activate_s"] - 1.0e-6) & (f["t"] <= order["via_s"] + 1.0e-6)
        assert np.max(z["speed_l"][selected]) > 0 and np.max(z["speed_r"][selected]) > 0
        assert np.any(selected & (z["speed_l"] > 0) & (z["speed_r"] > 0))
        for side in "lr":
            v = f["nodes_" + side]
            np.testing.assert_allclose(v[:, 0], z["tip_" + side], atol=1.0e-9)
            np.testing.assert_allclose(v[:, -1], z["end_" + side], atol=1.0e-9)
            axis = v[:, -1:] - v[:, :1]
            axis = axis / np.linalg.norm(axis, axis=2, keepdims=True)
            offset = v - v[:, :1]
            bow = np.linalg.norm(offset - (offset * axis).sum(axis=2, keepdims=True) * axis, axis=2).max(
                axis=1
            )
            np.testing.assert_allclose(bow, f["bow_" + side], atol=1.0e-12)
            measured = 1000 * bow[selected].max()
            assert measured == pytest.approx(r["sides"][side]["to_waypoint_mm"], abs=0.001)
            assert measured <= r["to_waypoint_mm"] + 1e-8
            assert np.all((np.diff(v, axis=1) * axis).sum(axis=2) > 0)
        assert 0 < r["to_waypoint_mm"] < r["after_switch_mm"] < 1.0
        assert r["after_switch_mm"] < max(r["left_mm"], r["right_mm"])


@pytest.mark.parametrize("key", ["h01", "h15"])
def test_long_direct_and_waypoint_flights_share_prior_motion_and_the_carrier_command(key):
    a = OUT / "via/direct" / key / "direct"
    b = OUT / "via/margin" / key / "via"
    with np.load(a / "flight.npz") as plain, np.load(b / "flight.npz") as extra:
        assert plain["t"][3080] == pytest.approx(30.8)
        for field in (
            "qpos",
            "qvel",
            "pod_l",
            "pod_r",
            "line_l",
            "line_r",
            "speed_l",
            "speed_r",
            "gimbal",
            "axes_l",
            "axes_r",
        ):
            np.testing.assert_array_equal(plain[field][:3081], extra[field][:3081])
        for field in ("t", "goal_p", "goal_q", "goal_v", "goal_w"):
            np.testing.assert_array_equal(plain[field], extra[field])
        assert extra["line_l"][3880] - plain["line_l"][3880] > 9.0
        assert extra["line_r"][3880] - plain["line_r"][3880] > 5.0
    for label in ("result.json", "refined.json"):
        r = read(a / label)
        m = read(b / label)
        assert r["route_ok"] and m["route_ok"]
        assert r["skin"]["exposure"]["jet_s"] > 0.12 and not r["skin"]["exposure"]["brief_ok"]
        assert not r["new_order_pass"] and "lock" not in r
        assert not m["skin"]["hits"] and m["new_order_pass"] and "lock" in m
