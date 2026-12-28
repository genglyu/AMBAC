"""Regression tests for the moving armour, pilot valves and exhaust budget."""

# ruff: noqa: E402
import json
import os
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import D2R, fk
from ambac.twin.condition import assemble, template
from ambac.twin.controller import NoSolution, Request, record_state
from ambac.twin.feedback import Feedback
from ambac.twin.feedback_flight import rollout
from ambac.twin.impact import event
from ambac.twin.ms_bones import survey
from ambac.twin.ms_model import FOLDER, REVISIONS
from ambac.twin.ms_release import release
from ambac.twin.ms_trim import OUT, SCREENED
from ambac.twin.ms_vector import RATE, MainDrive, validate
from ambac.twin.plume import Budget, Exposure


def read(path):
    return json.loads(path.read_text())


@pytest.mark.parametrize("name", sorted(REVISIONS))
def test_revisions_round_trip_through_registered_rigs(name):
    key, _ = REVISIONS[name]
    req = Request.parse({"state": {"vehicle": name}})
    c = req.craft
    assert (req.supply, req.self_contact, req.plume) == ("native", "allow", "strict")
    r = c.vehicle("native")
    p = c.plant
    assert r.bank + sum(r.caps[~r.aux]) == pytest.approx(template(key).thrust)
    # The hilt is present on the rack or in the left hand, never both.
    fixed_kg = 250.0 if name in ("rx78_ms_grille_saber", "rx78_ms_grille_rack", "rx78_ms_grille_grip") else 0.0
    assert r.mass == pytest.approx(template(key).gross + fixed_kg - 11019.888 * len(p.released))
    assert not r.at(c.q).w.any() and r.d.ncon == 0
    assert r.m.npair > 0 and not r.m.opt.gravity.any()
    root = FOLDER / "plants" / name
    assert (root / (key + ".urdf")).stat().st_size > 1024
    host = mj.MjModel.from_xml_path(str(root / "physical.xml"))
    assert host.npair == r.m.npair and host.nsite == r.ng
    np.testing.assert_allclose(host.body_mass, r.m.body_mass, atol=1.0e-7)
    info = read(root / "revision.json")
    assert info["rcs_budget_N"] == pytest.approx(r.bank)
    assert info["replaced_sites"] == p.data["replaced_sites"]
    assert not set(info["replaced_sites"]) & set(r.names)
    assert set(info["replaced_sites"].values()) <= set(r.names)
    assert Request.parse(req.export()).export() == req.export()


@pytest.mark.parametrize("side", ["l", "r"])
def test_shoulder_mouth_force_and_moment_follow_rotating_link(side):
    c = assemble("rx78_ms_grille", physical=True)
    p = c.plant
    r = c.vehicle("native")
    sites = [m for m in p.scan["shoulder_vents"] if m["name"].endswith("_" + side)]
    assert len(sites) == 2
    link = "upper_" + side
    j0 = 0 if side == "l" else 4
    positions = []
    for angles in ((0, 0, 0, 0), (65, 42, -25, 0), (65, 42, -25, 81)):
        q = c.q * 0
        q[j0 : j0 + 4] = np.deg2rad(angles)
        x = r.at(q)
        origin, R = fk(p.joints, q)[link]
        for site in sites:
            j = r.names.index(site["name"])
            assert p.ports[j].link == link and r.aux[j] and r.caps[j] > 0
            lever = np.array(site["center_m"]) - p.pivots["shoulder_" + side]
            np.testing.assert_allclose(x.r[j], origin + R @ lever, atol=1.0e-11)
            np.testing.assert_allclose(x.n[j], R @ site["axis"], atol=1.0e-11)
            np.testing.assert_allclose(x.B[3:, j], np.cross(x.r[j] - x.c, x.n[j]), atol=1.0e-11)
        a, b = [r.names.index(m["name"]) for m in sites]
        assert 0.49 < np.linalg.norm(x.r[a] - x.r[b]) < 0.51
        positions.append(np.r_[x.r[a], x.n[a]])
    assert np.linalg.norm(positions[0] - positions[1]) > 0.5
    np.testing.assert_allclose(positions[1], positions[2], atol=1.0e-10)
    label = "left_arm" if side == "l" else "right_arm"
    loss = event(dict(vehicle=c.name), dict(missing=[label]))
    assert link in loss["dropped_links"]
    assert all(loss["state"]["ports"][s["name"]] == 0.0 for s in sites)
    nxt = Request.parse(dict(state=loss["state"]))
    damaged = nxt.craft.vehicle("native")
    assert all(s["name"] not in damaged.names for s in sites)


def test_archive_branches_and_deployment_channels():
    path = os.environ.get("AMBAC_MS_ARCHIVE")
    if not path:
        pytest.skip("Provide AMBAC_MS_ARCHIVE for GLB hierarchy checks")
    data = survey(Path(path))
    assert data == read(OUT / "branches.json")
    rx = data["rx78"]
    assert {(v["parent"], v["bone"], v["upper"]) for v in rx["shoulders"].values()} == {
        (12, 23, 13),
        (25, 35, 26),
    }
    clips = rx["clips"].values()
    for shell, parent in [("23", "12"), ("35", "25")]:
        assert max(c[shell]["from_first_deg"] for c in clips) < 0.001
        assert max(c[parent]["from_first_deg"] for c in clips) > 60.0
    assert max(c["33"]["from_first_deg"] for c in data["zeong"]["clips"].values()) > 40.0


def test_small_circular_ports_are_measured_but_line_of_sight_gated():
    for name, prefix, n, off in [
        ("ball_ms_crown", "crown_", 4, {"crown_aft"}),
        (
            "oggo_ms_rcs",
            "barrel_",
            8,
            {"barrel_fore_l", "barrel_aft_l", "barrel_center_l", "barrel_center_r"},
        ),
        ("oggo_ms_duct", "barrel_", 8, {"barrel_fore_l", "barrel_aft_l"}),
    ]:
        r = assemble(name).vehicle("native")
        assert sum(k.startswith(prefix) for k in r.names) == n
        assert {k for k, u in zip(r.names, r.caps, strict=True) if not u} == off


def test_housings_are_one_axis_and_release_retains_the_pointing_state():
    c = assemble("zeong_ms_wire", physical=True)
    r = c.vehicle("native")
    d = MainDrive(r, validate(c, {}, True), True)
    assert len(d.ids) == 11 and len(d.pitch) == 4
    assert sum(d.enabled()) == 7
    assert {d.names[i] for i in d.aft} == {"back_l", "back_r"}
    assert all("waist" not in k for k in d.names)
    assert c.plant.data["non_propulsive"]
    d.end = d.start.copy()
    d.end[d.aft, 0] = 48 * D2R
    d.end[d.front, 0] = -14 * D2R
    assert sum(d.enabled()) == 7
    d.start = d.end.copy()
    assert d.enabled().all()
    shifted = d.sites(d.set_at(1.0))
    assert np.linalg.norm(shifted[d.aft] - d.rest[d.aft]) > 0.01
    fixed = np.setdiff1d(np.arange(len(d.ids)), d.aft)
    np.testing.assert_allclose(shifted[fixed], d.rest[fixed])
    axes = d.export()
    with pytest.raises(ValueError):
        validate(c, axes)
    with pytest.raises(ValueError):
        validate(c, dict(axes, chest_l=[0.0, 0.1, np.sqrt(0.99)]), True)
    with pytest.raises(ValueError):
        validate(c, dict(axes, front_r=[0.1, 0.0, np.sqrt(0.99)]), True)
    state = dict(
        vehicle=c.name, nozzle_axes=axes, rear_deploy=True, plume_used=dict(jet_s=0.04, full_s=0.006)
    )
    for post in (
        release(state, "lr", 16000.0, centering=1.0),
        event(state, dict(ports=dict(front_l=0.0))),
    ):
        a = post["state"]
        assert a["rear_deploy"] and a["plume_used"] == state["plume_used"]
        for key, v in axes.items():
            np.testing.assert_allclose(a["nozzle_axes"][key], v, atol=1.0e-10)


@pytest.mark.parametrize("name", ["rx78_ms_grille", "zaku_ms_outer"])
def test_backpack_rate_gate_and_rejected_tick(monkeypatch, name):
    ctrl = Feedback(dict(state=dict(vehicle=name, velocity_m_s=[-0.1, 0.1, -2.0])))
    r = ctrl.rig
    drive = r.swivel
    assert not drive.enabled().any()
    x = ctrl.start

    def observe():
        return ctrl.step(x.q, x.dq, x.R, x.w, x.v)

    def reject(*args, **kwargs):
        assert np.linalg.norm(drive.end - drive.start) > 0.0
        raise NoSolution("test after pointing")

    before = drive.export()
    with monkeypatch.context() as stub:
        stub.setattr(ctrl, "allocate", reject)
        with pytest.raises(NoSolution, match="test after pointing"):
            observe()
    assert before == drive.export()
    for _ in range(16):
        cmd = observe()
        assert not cmd.levels[drive.ids[~drive.enabled()]].any()
        assert (
            np.max(np.linalg.norm(drive.end - drive.start, axis=1)) <= RATE * D2R * ctrl.period + 1.0e-10
        )
    assert drive.enabled().any()
    assert np.linalg.norm(drive.sites(drive.set_at(1.0)) - drive.rest) > 0.05


def test_one_budget_for_all_jet_seconds_without_double_charging_a_pair():
    b = Budget()
    live = np.array([True, True])
    caps = np.ones(2) * 100
    assert b.available(0.04) == 0.25
    assert b.commit(0.04, live, np.array([20.0, 20.0]), caps)
    assert b.available(0.04) == pytest.approx(0.1)
    assert not b.commit(0.04, live, np.array([2.0, 2.0]), caps)
    assert b.seconds == pytest.approx(0.08) and b.full == pytest.approx(0.016)
    assert b.commit(0.04, live, np.array([0.0, 10.0]), caps)
    assert Budget(b.export()).available(0.01) == 0.0
    assert not Budget().commit(0.01, live, np.array([26.0, 0.0]), caps)
    t = np.arange(5) * 0.01
    audit = Exposure(t, dict(jet_s=0.04, full_s=0.003))
    u = np.array([0.0, 10.0, 10.0, 0.0, 0.0])
    for k in ("foot", "shin"):
        for i in (2, 3):
            audit.touch("main", k, i, u, 100.0)
    result = audit.report()
    assert not result["clear"] and result["brief_ok"] and len(result["pairs"]) == 2
    assert result["jet_s"] == pytest.approx(0.06)
    assert result["full_s"] == pytest.approx(0.005)
    np.testing.assert_allclose(audit.history()[-1], [0.06, 0.005])
    for reason in ("protected", "core"):
        a = Exposure(t)
        a.touch("main", "part", 2, u, 100.0, **{reason: True})
        assert not a.report()["brief_ok"] and a.report()["core_or_protected"]


@pytest.mark.parametrize(
    "bad",
    [
        {},
        None,
        {"jet_s": 0.13, "full_s": 0.0},
        {"jet_s": 0.1, "full_s": 0.021},
        {"jet_s": 0.02, "full_s": 0.006},
        {"jet_s": False, "full_s": 0.0},
    ],
)
def test_reject_invalid_exposure(bad):
    with pytest.raises(ValueError):
        Request.parse(dict(state=dict(vehicle="rx78_ms_grille", plume_used=bad)))


def test_reobserve_full_dynamic_state_including_new_failure_and_budget():
    job = read(OUT / "zaku_reverse_brief" / "input.json")
    job["state"]["plume_used"] = dict(jet_s=0.04, full_s=0.001)
    jet = "main_r"
    run = rollout(job, disable={0.16: [jet]})
    a = run.series
    c = Request.parse(job).craft
    off = next(i for i, p in enumerate(c.plant.ports) if p.name == jet)
    assert not a["failed"][:16].any() and a["failed"][16:, off].all()
    assert not a["u"][16:, off].any()
    assert np.all(np.diff(a["edge_used"], axis=0) >= -1.0e-12)
    for i in (15, 16, 19, -1):
        state = record_state(c, a, i)
        assert state["ports"].get(jet, 1.0) == float(i == 15)
        assert state["plume_used"]["jet_s"] >= 0.04
        req = Request.parse(dict(state=state))
        assert req.plume == "brief"
        np.testing.assert_allclose(list(req.nozzle_axes.values()), a["gimbal"][i], atol=1.0e-10)
        np.testing.assert_allclose(req.craft.dq, a["qvel"][i, 6:], atol=1.0e-9)
    assert run.report["disabled_at_end"] == [jet]


def test_full_screened_records_and_refined_clearances():
    rows = [r for r in read(OUT / "summary.json") if r["variant"] in SCREENED]
    assert len(rows) == 75
    mesh = {r["id"]: r for r in read(OUT / "mesh.json")}
    edges = []
    for row in rows:
        log = mesh[row["id"]]
        assert row["passed"] and log["both_pass"]
        if not log["exposure"]["clear"]:
            assert row["variant"] == "brief"
            edges.append(row["id"])
        for tag in (log, log["refined"]):
            e = tag["exposure"]
            assert e["brief_ok"] and not e["core_or_protected"]
    assert sorted(edges) == ["rx78_reverse_brief", "zaku_lateral_brief", "zaku_reverse_brief"]
    edge = mesh["zaku_reverse_brief"]
    assert edge["exposure"]["jet_s"] == pytest.approx(0.05)
    assert edge["refined"]["exposure"]["jet_s"] == pytest.approx(0.045)


def test_projected_foot_union_is_orientation_and_overlap_invariant():
    from ambac.twin.ms_edge import weights

    # Positive-x half disk covered by two triangles, twice. Closed-form
    # first moments are 2/(3 pi) and 8/(15 pi) for the two distributions.
    corners = np.array([[0.0, -2.0], [2.0, -2.0], [2.0, 2.0], [0.0, 2.0]])
    a = corners[np.array([[0, 1, 2], [0, 2, 3]])]
    faces = np.concatenate((a, a[:, ::-1], a[0:1] * 0))
    np.testing.assert_allclose(
        weights(faces, 8192), [[0.5, 2 / (3 * np.pi), 0.0], [0.5, 8 / (15 * np.pi), 0.0]], atol=1.0e-8
    )
    np.testing.assert_allclose(weights(a + 3.0, 512), 0.0)
    np.testing.assert_allclose(
        weights(np.concatenate((a, -a)), 1024), [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0]], atol=1.0e-12
    )


def test_intercepted_momentum_is_not_full_valve_impulse():
    r = read(OUT / "edge/coverage.json")
    for entry in r:
        if entry["alpha_deg"] == 3.0:
            assert not entry["peak_uniform"]
        else:
            assert 0.00158 < entry["peak_uniform"] < 0.00160
    response = read(OUT / "edge/response.json")
    assert len(response) == 4
    for row in response:
        assert row["skin"]["exposure"]["brief_ok"]
        assert row["cutoff_s"] == pytest.approx(18.16)
        assert max(row["P_error_Ns"], row["H_error_Nms"]) < 1.0e-5
        assert row["delta_joint_at_exit_deg"] < 0.00016
        if row["id"].startswith("uniform"):
            assert 0.46 < row["axial_impulse_Ns"] < 0.48
        else:
            assert 0.010 < row["axial_impulse_Ns"] < 0.011
        z = np.load(OUT / "edge" / row["id"] / "flight.npz")
        assert np.linalg.norm(z["plume_transfer"][-1, :3]) == pytest.approx(row["secondary_P_Ns"])
        assert not z["plume_transfer"][z["t"] < 0.55].any()
        assert np.max(abs(np.diff(z["plume_transfer"][z["t"] > 0.61], axis=0))) < 1.0e-11


def test_dual_axis_armour_counterfactual_is_separate_from_normal_mounts(tmp_path):
    from ambac.twin.ms_guard import FOLDER as guard
    from ambac.twin.ms_guard import setup
    from ambac.twin.ms_model import measurements

    p, r = setup(tmp_path, shared_only=True)
    assert p.scan["armour"]["l"]["link"] == "shoulder_out_l_bearing"
    assert measurements()["models"]["rx78"]["armour"]["l"]["link"] == "upper_l"
    j = r.names.index("shoulder_fore_l")
    a = r.at(p.q)
    b = r.at(p.q + np.eye(len(p.q))[2] * 0.55)
    np.testing.assert_allclose(a.r[j], b.r[j], atol=1.0e-10)
    np.testing.assert_allclose(a.n[j], b.n[j], atol=1.0e-10)
    s = read(guard / "branch/results.json")
    assert s["ambac"]["first_continuously_clear_s"] == pytest.approx(1.21)
    for kind in ("ambac", "rcs"):
        assert s[kind]["on_target"] and s[kind]["refined"]["on_target"]
    a = np.load(guard / "ambac.npz")
    b = np.load(guard / "branch/ambac.npz")
    np.testing.assert_allclose(a["qpos"], b["qpos"], atol=1.0e-10)
    assert np.linalg.norm(a["shoulder_mouth"][-1, 0] - b["shoulder_mouth"][-1, 0]) > 0.65
