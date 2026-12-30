"""Calibration, controller and separation regression checks for the user's five rigs."""

# ruff: noqa: E402
import os
from copy import deepcopy
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import fk
from ambac.twin.condition import assemble, template
from ambac.twin.contact_path import corridor
from ambac.twin.controller import Request, Snapshot
from ambac.twin.design_data import DATA, ORDER
from ambac.twin.feedback import Feedback
from ambac.twin.feedback_flight import rollout
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_inputs import models_at
from ambac.twin.ms_model import CANT_DEG, FOLDER, PROFILES, measurements
from ambac.twin.ms_mount import rebake
from ambac.twin.ms_release import components, release
from ambac.twin.ms_scan import ROT, fit, scan
from ambac.twin.ms_separation import ballistic, brace
from ambac.twin.ms_trials import archive, load, read
from ambac.twin.stance import certificate


def test_recover_a_tilted_nozzle_from_irregular_samples():
    theta = np.arange(17) * np.pi * 2 / 17
    centre = np.array([8.0, -11.0, 4.0])
    R = Rotation.from_euler("ZYX", [140.0, 48.0, -25.0], degrees=True)
    axis = R.apply([0, 0, 1])
    points = centre + 1.4 * R.apply(np.array([np.cos(theta), np.sin(theta), 0 * theta]).T)
    for sign in [-1, 1]:
        result = fit(points[::-1], sign * axis)
        np.testing.assert_allclose(result["center_glb_m"], centre, atol=1e-12)
        np.testing.assert_allclose(result["reaction_glb"], sign * axis, atol=1e-12)
        assert result["radius_glb_m"] == pytest.approx(1.4)
        assert result["max_gap_deg"] == pytest.approx(360 / 17)


def test_optional_source_round_trip(tmp_path):
    archive_path = os.environ.get("AMBAC_MS_ARCHIVE")
    if not archive_path:
        pytest.skip("Set AMBAC_MS_ARCHIVE to check the local source meshes")
    path = Path(archive_path)
    assert scan(path) == measurements()
    base = measurements()["models"]["zeong"]
    original = tmp_path / "original.glb"
    with models_at(path) as files:
        original.write_bytes(files.read(base["member"]))
    fixed = rebake(original, base, tmp_path / "mounted.glb")
    assert fixed["vertices"] == 22971 and fixed["texture_count"] == 21
    assert fixed["source"] == base["sha256"] and fixed["vertex_error_max_m"] < 2e-6
    assert fixed["sha256"] == read(FOLDER / "mount.json")["sha256"]


@pytest.mark.parametrize("key", ORDER)
def test_survey_is_rigid_and_uses_the_correct_reference_height(key):
    d = measurements()["models"][key]
    assert np.linalg.det(ROT) == pytest.approx(1.0)
    assert d["datum_glb_m"] * d["scale"] == pytest.approx(DATA[key]["height_m"])
    assert len(d["rings"]) == dict(rx78=6, zaku=4, ball=11, zeong=7, oggo=2)[key]
    for r in d["rings"]:
        assert len(r["samples"]) == r["vertices"]
        assert r["vertices"] >= 10 and r["max_gap_deg"] < 1.3 * 360 / r["vertices"]
        assert max(r["plane_residual_m"], r["radius_residual_m"]) < 0.001
        np.testing.assert_allclose(
            d["scale"] * ROT @ (np.array(r["center_glb_m"]) - d["origin_glb_m"]), r["center_m"]
        )
        np.testing.assert_allclose(ROT @ r["reaction_glb"], r["axis"])
        assert np.linalg.norm(r["axis"]) == pytest.approx(1.0)
    for p in d["pivots"].values():
        np.testing.assert_allclose(
            d["scale"] * ROT @ (np.array(p["glb_m"]) - d["origin_glb_m"]), p["body_m"]
        )


@pytest.mark.parametrize("name", tuple(PROFILES))
def test_rigs_rebuild_and_apply_metered_wrenches(name):
    key, mode = PROFILES[name]
    c = assemble(name, physical=True)
    r = c.vehicle("native")
    p = template(name)
    old = template(key)
    assert r.m.nv == len(c.q) + 6 and r.m.npair > 0 and not r.m.opt.gravity.any()
    assert r.bank + sum(r.caps[~r.aux]) == pytest.approx(old.thrust)
    assert r.mass == pytest.approx(old.gross - len(p.released) * 11019.888)
    assert all(np.linalg.eigvalsh(b["inertia"]).min() > 0 for b in p.blocks.values())
    assert p.data["glb_sha256"] == measurements()["models"][key]["sha256"]
    assert not r.at(c.q).w.any() and r.d.ncon == 0
    fresh = mj.MjModel.from_xml_path(str(FOLDER / "plants" / name / (key + ".xml")))
    assert fresh.nsite == r.m.nsite
    np.testing.assert_allclose(fresh.body_mass, r.m.body_mass, atol=1e-7)
    if mode == "ms_ports":
        # Same kinodynamics at the same shape. The mass and coupling blocks
        # cannot change silently when just the main outlets are exchanged.
        legacy = assemble(key + "_nominal", physical=True).vehicle("native")
        legacy.at(c.q)
        np.testing.assert_allclose(r.M, legacy.M, atol=1e-7)
    if p.full:
        datum = r.at(c.q * 0)
        for mark in p.registration:
            i = r.names.index(mark["name"])
            assert r.m.body(r.bodies[i]).name == mark["link"]
            u = datum.n[i]
            lip = np.array(mark["center_m"])
            if p.cant and r.main[i]:
                pivot = np.asarray(mark["pivot_m"])
                lip = pivot + Rotation.from_euler("Y", CANT_DEG[key], degrees=True).apply(lip - pivot)
            np.testing.assert_allclose(datum.r[i] + u * mark["exit_extension_m"], lip, atol=1e-6)
            np.testing.assert_allclose(datum.B[3:, i], np.cross(lip - datum.c, u), atol=1e-6)
            assert r.ports[i]["radius_m"] == pytest.approx(mark["radius_m"])


def test_rigid_yellow_rectangles_follow_bent_elbows_and_cannot_supply_carrier():
    c = assemble("zeong_ms", physical=True)
    p = c.plant
    r = c.vehicle("native")
    assert np.count_nonzero(r.main) == 7
    q = c.q + np.deg2rad([11, 5, 9, -2, -3, 6])
    frame = fk(p.joints, q)
    state = r.at(q)
    for s, m in p.scan["mounts"].items():
        R = np.array(m["rotation"])
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
        assert np.linalg.det(R) > 0 and m["pin_radius_m"] < m["bore_radius_m"]
        np.testing.assert_allclose(R @ m["seat_raw_m"] + m["translation_m"], m["seat_m"])
        np.testing.assert_allclose(
            np.array(m["pin_tip_m"]) - m["seat_m"], m["insertion_m"] * np.array(m["axis"]), atol=1e-13
        )
        assert 3.24 < m["raw_seat_tip_distance_m"] < 3.25
        assert m["insertion_m"] == pytest.approx(0.25, abs=1e-6)
        props, ports, B = components(p, s)
        assert len(ports) == 4 and all(j.link == "fore_" + s for j in ports)
        assert np.linalg.matrix_rank(B) == 3 and props["mass"] == pytest.approx(11019.888)
        x, A = frame["fore_" + s]
        pivot = p.pivots["elbow_" + s]
        for port in m["outlets"]:
            j = r.names.index(port["name"])
            assert not r.usable[j] and not r.caps[j]
            corners = np.array(port["corners_m"])
            assert corners.shape == (4, 3)
            np.testing.assert_allclose(corners.mean(0), port["center_m"], atol=1.0e-7)
            np.testing.assert_allclose(state.r[j], x + A @ (corners.mean(0) - pivot), atol=1e-7)
            np.testing.assert_allclose(state.n[j], A @ port["axis"], atol=1e-7)
            np.testing.assert_allclose(np.sort(port["span_m"]), [0.297, 0.731], atol=0.001)


def test_sole_and_pod_attachments_are_distinct():
    for name, joint, port, turns in (
        ("rx78_ms", "knee_l", "sole1_l", True),
        ("zaku_ms", "knee_r", "sole1_r", True),
        ("oggo_ms", "drum_pitch_l", "pod_l", False),
        ("oggo_ms_turn", "drum_pitch_l", "pod_l", True),
    ):
        c = assemble(name)
        r = c.vehicle("native")
        j = r.names.index(port)
        q = c.q
        base = r.at(q)
        q[[k.name for k in c.table].index(joint)] += 0.1
        moved = r.at(q)
        assert (np.linalg.norm(moved.n[j] - base.n[j]) > 0.05) == turns
        assert (np.linalg.norm(moved.r[j] - base.r[j]) > 0.05) == turns


@pytest.mark.parametrize("sides", ["l", "r", "lr"])
@pytest.mark.parametrize("kick", [0.0, 8000.0])
def test_unlatch_keeps_the_pin_and_conserves_the_joint_state(sides, kick):
    state = dict(
        vehicle="zeong_ms",
        attitude_zyx_deg=[29, -17, 62],
        com_m=[-10, 3, 1],
        omega_body_deg_s=[5, -8, 4],
        velocity_m_s=[1, 2, 3],
        joints={
            "elbow_l": dict(angle_deg=40, rate_deg_s=4),
            "pitch_r": dict(angle_deg=14, rate_deg_s=-3),
        },
        ports={"aft_1": 0.5, "front_r": 0},
    )
    copy = deepcopy(state)
    e = release(state, sides, kick)
    assert state == copy and set(e["units"]) == set(sides)
    assert e["after_kg"] == pytest.approx(231900.0 - len(sides) * 11019.888)
    assert max(e[k] for k in ("P_error_Ns", "H_error_Nms", "energy_error_J", "mass_error_kg")) < 1e-5
    assert (e["separation_work_J"] > 0) == bool(kick)
    post = Request.parse(dict(state=e["state"], options=dict(emergency=True)))
    before = Request.parse(dict(state=state))
    assert post.craft.name == "zeong_ms_free_" + sides
    prior = Snapshot.start(before, before.craft.vehicle("native"))
    rig = post.craft.vehicle("native")
    now = Snapshot.start(post, rig)
    np.testing.assert_allclose(now.pos, prior.pos, atol=1.0e-9)
    if not kick:
        np.testing.assert_allclose(now.vel, prior.vel, atol=1.0e-9)
    assert rig.caps[rig.names.index("front_r")] == 0
    for side, unit in e["units"].items():
        assert "fore_" + side not in post.craft.absent
        assert all(p not in rig.names for p in unit["port_names"])
        assert np.linalg.norm(unit["applied_Ns"]) == pytest.approx(kick)
        poses, vel, res = ballistic(unit, 121, 0.005)
        assert max(res.values()) < 1e-5
        np.testing.assert_allclose(poses[-1, :3], np.array(unit["com_m"]) + 0.6 * vel[0, :3], atol=1e-10)
    with pytest.raises(ValueError, match="not attached"):
        release(e["state"], sides[0])


def test_invalid_and_successive_releases():
    for state, sides, impulse in (
        (dict(vehicle="ball_ms"), "l", 0),
        (dict(vehicle="zeong_ms"), "rl", 0),
        (dict(vehicle="zeong_ms"), "", 1),
        (dict(vehicle="zeong_ms"), "l", -1),
        (dict(vehicle="zeong_ms", limbs={"left_arm": "missing"}), "l", 0),
    ):
        with pytest.raises(ValueError):
            release(state, sides, impulse)
    left = release(dict(vehicle="zeong_ms"), "l")
    both = release(left["state"], "r")
    assert both["state"]["vehicle"] == "zeong_ms_free_lr"
    assert both["after_kg"] == pytest.approx(209860.224)


def test_brace_uses_a_free_base_and_keeps_the_velocity_at_unlock():
    change, coast, job = brace("lr", 8000.0, 1.0, 0.01)
    assert len(coast["t"]) == 101
    assert max(change["coast_P_error_Ns"], change["coast_H_error_Nms"]) < 1.0e-5
    assert not coast["qvel"][:, 6:].any() and abs(coast["qvel"][0, :6]).max() > 0.01
    ctrl = Feedback(job)
    np.testing.assert_allclose(ctrl.start.pos, coast["qpos"][-1], atol=1e-9)
    np.testing.assert_allclose(ctrl.start.vel, coast["qvel"][-1], atol=1e-9)


def test_bounded_ray_allows_zero_and_obeys_all_valves():
    c = assemble("ball_ms")
    r = c.vehicle("native", q=c.q)
    x = r.at(c.q, accel=np.array([0.0, 0.0, 1.0]))
    with pytest.raises(ValueError):
        r.capacity(r.at(c.q))
    zeros, amp = r.capacity(x, permitted=~np.ones_like(r.usable))
    assert not zeros.any() and amp == 0
    allowed = r.usable.copy()
    allowed[r.names.index("back_l")] = False
    u, amp = r.capacity(x, permitted=allowed)
    assert np.isfinite(amp) and amp > 0
    assert not u[~allowed].any() and max(u - r.caps) < 1.0e-5 and u[r.aux].sum() <= r.bank + 1.0e-5
    np.testing.assert_allclose(x.B @ u, amp * x.w, atol=1e-5)
    assert max(abs(amp * x.tau - x.D @ u) - r.effort) < 1.0e-5


def test_joint_corridor_honours_actual_contact_pairs():
    req, r, _, inv = initial("zeong_ms")
    lo, hi = corridor(inv)
    assert np.all(lo >= r.range[0]) and np.all(hi <= r.range[1])
    assert (lo > r.range[0]).any() or (hi < r.range[1]).any()
    for i in range(len(lo)):
        for edge in [lo, hi]:
            q = req.craft.q.copy()
            q[i] = edge[i]
            r.at(q)
            assert not r.d.ncon


def test_positive_spanning_needs_more_than_rank():
    job = dict(state=dict(vehicle="ball_ms_bracket"), options=dict(supply="rcs", posture="unmask"))
    f = Feedback(job)
    r = f.rig
    a = f.stance_report["before"]
    assert a["rank"] == 6 and not a["positive"]
    q = f.craft.q
    q[f.stance[0]] = f.stance[1]
    x = r.at(q)
    on = f.enabled & ~f.geometry.shadow(r.d, f.enabled)
    b = certificate(r, x, on)
    assert b["positive"] and min(b["weights"]) > 0
    np.testing.assert_allclose(x.B[:, on] @ b["weights"], 0, atol=1.0e-7)
    assert sum(b["weights"]) == pytest.approx(on.sum())


def test_posture_replans_only_after_observing_the_valve_failure():
    job = read(FOLDER / "placement/unmask/ball_fresh_093/input.json")
    job["options"]["posture"] = "replan"
    ctrl = Feedback(job)
    d = ctrl.start
    initial = (d.q, d.dq, d.R, d.w, d.v)
    baseline = ctrl.step(*initial)
    assert not ctrl.stance_report["updates"]
    cmd = ctrl.step(*initial, disabled=["rcs_aux_9"])
    assert ctrl.stance_report["updates"][0]["changed"]
    assert cmd.levels[ctrl.rig.names.index("rcs_aux_9")] == 0
    assert not np.allclose(baseline.ddq, cmd.ddq)
    ctrl.step(*initial, disabled=["rcs_aux_9"])
    assert len(ctrl.stance_report["updates"]) == 1
    ctrl.step(*initial)
    assert len(ctrl.stance_report["updates"]) == 2


def test_frozen_failure_schedule_and_no_reset_on_short_closed_loop():
    row = next(r for r in archive() if r["id"] == "zeong_lost_moving_valve")
    a, b = load(row, "legacy"), load(row, "corrected")
    assert a.events == b.events and b.events
    assert a.job["state"] | {"vehicle": "zeong_ms"} == b.job["state"]
    job = dict(
        state=dict(vehicle="zeong_ms", velocity_m_s=[2, 0, 0]),
        goal=dict(velocity_m_s=[2, 0, 0]),
        options=dict(supply="native"),
    )
    sim = rollout(job)
    assert not sim.series["u"].any() and not sim.series["tau"].any()
    np.testing.assert_allclose(sim.series["com"][-1] - sim.series["com"][0], [4, 0, 0], atol=1.0e-9)
