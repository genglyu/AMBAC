"""Bare simulation requests, measured sites, actual valve geometry and equipment."""

# ruff: noqa: E402
import json
from hashlib import sha256
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin import installed, shoulder
from ambac.twin.common import fk
from ambac.twin.condition import assemble
from ambac.twin.control.adaptive.body import calibrated
from ambac.twin.control.retained import load_bank
from ambac.twin.controller import Request
from ambac.twin.feedback import Feedback, command
from ambac.twin.installed import ALLOWED, FOLDER, VERSION
from ambac.twin.ms_inputs import UNPACKED
from ambac.twin.ms_module import CAP
from ambac.twin.ms_reel import Experiment
from ambac.twin.ms_vector import MainDrive
from ambac.twin.outfit import CHOICES, equipment

COUNTS = dict(rx78=10, zaku=4, ball=10, zeong=17, oggo=6)
mesh_only = pytest.mark.skipif(not UNPACKED.exists(), reason="Requires the local measured GLBs")


@pytest.mark.parametrize("key", COUNTS)
def test_shared_joint_stops(key):
    """Every movable axis must bind a finite interval in the published URDF."""
    rig = installed.published(key)
    for joint, pose in zip(rig.joints, rig.q, strict=True):
        ref = rig.model.joint(joint.name)
        assert ref.limited[0]
        low, high = ref.range
        assert np.isfinite([low, high]).all() and low < high
        np.testing.assert_allclose(ref.range, np.deg2rad(joint.limits), rtol=0, atol=1e-12)
        assert low - 1e-12 <= pose <= high + 1e-12


@pytest.mark.parametrize("key", ["rx78", "zaku"])
def test_cycle_travel_is_independent_of_sampling(key):
    from ambac.twin.path import shape

    rig = installed.published(key)
    u = np.linspace(0, 1, 401)
    for shared in (True, False):
        q = shape(key, u, 1.8, shared=shared)
        single = shape(key, u[37:38], 1.8, shared=shared)
        np.testing.assert_allclose(single, q[37:38], rtol=0, atol=1e-12)
        np.testing.assert_allclose(q[[0, -1]], np.stack([rig.q] * 2), rtol=0, atol=1e-12)
        for i, joint in enumerate(rig.joints):
            low, high = rig.model.joint(joint.name).range
            assert low <= q[:, i].min() <= q[:, i].max() <= high


@mesh_only
@pytest.mark.parametrize("key", ["rx78", "zaku"])
def test_ankle_exterior_clears_shank_over_entire_urdf_range(key):
    from ambac.twin.ankle_clearance import audit

    results = audit(key)["feet"]
    assert set(results) == {"l", "r"}
    for side in results.values():
        assert side["lower_bound_m"] >= 0.010
        assert side["foot_faces"] > side["socket_faces"] > 0
        assert all(low <= 0 <= high for low, high in side["limits_deg"])


@pytest.mark.parametrize("key", COUNTS)
def test_simulator_reads_committed_sites_only(key):
    plant = assemble(key).plant
    request = Request.parse(dict(state=dict(vehicle=key)))
    agent = calibrated(key)
    path = FOLDER / key / (key + ".urdf")
    from ambac.twin.build import compile_urdf

    model = mj.MjModel.from_xml_string(compile_urdf(path))
    mounts = {
        j.get("name")[6:]: j.find("parent").get("link")
        for j in ET.parse(path).findall("joint")
        if j.get("type") == "fixed"
    }
    observed = {p["name"]: p for p in plant.registration}
    assert set(mounts) == set(observed) == set(ALLOWED[key].split())
    assert len(mounts) == COUNTS[key] == model.nsite == plant.model.nsite
    assert request.supply == "native" and request.self_contact == "allow"
    assert request.craft.spec["installation"] == VERSION
    assert agent.craft.spec["urdf_sha256"] == sha256(path.read_bytes()).hexdigest()
    assert not set(plant.data["inhibited"]).intersection(mounts)
    for name, mark in observed.items():
        assert mounts[name] == mark["link"] == model.body(model.site(name).bodyid[0]).name
        np.testing.assert_allclose(plant.model.site(name).pos, mark["local_m"], atol=1e-9)
        np.testing.assert_allclose(agent.m.site(name).pos, model.site(name).pos, atol=1e-9)
    data = command(dict(state=dict(vehicle=key), goal=dict(velocity_m_s=[0.4, 0, 0.3])))
    assert data["urdf_sha256"] == agent.craft.spec["urdf_sha256"]
    assert set(data["ports"]) == set(mounts)
    for p in data["ports"].values():
        assert 0 <= p["thrust_N"] <= p["capacity_N"] + 1e-5
        if p["blocked"]:
            assert p["thrust_N"] == 0


@mesh_only
@pytest.mark.parametrize("key", COUNTS)
def test_recover_installed_set_from_archived_surface_check(key):
    from ambac.twin.ms_authority import Station

    s = Station(UNPACKED, key, "visible")
    if s.drive:
        s.drive.start = s.drive.end = s.drive.home
        s.drive.set_at(1)
    visible = set(np.array(s.r.names)[s.gate()])
    modules = {f"hand_{j}_{side}" for j in range(1, 5) for side in "lr"} if key == "zeong" else set()
    assert set(ALLOWED[key].split()) == visible | modules


def test_changed_urdf_is_rejected_before_planning(tmp_path, monkeypatch):
    key = "zaku"
    folder = tmp_path / key
    folder.mkdir()
    path = folder / "zaku.urdf"
    original = FOLDER / key / path.name
    path.write_text(original.read_text().replace("sole1_l", "shoulder_aft_l"))
    monkeypatch.setattr(installed, "FOLDER", tmp_path)
    with pytest.raises(ValueError, match="changed surveyed"):
        installed.published(key)


def test_changed_supply_is_rejected_even_with_original_urdf(tmp_path, monkeypatch):
    key = "zeong"
    folder = tmp_path / key
    folder.mkdir()
    (folder / "zeong.urdf").write_bytes((FOLDER / key / "zeong.urdf").read_bytes())
    rig = json.loads((FOLDER / key / "rig.json").read_bytes())
    rig["ports"][0]["limit"] += 1
    (folder / "rig.json").write_text(json.dumps(rig))
    monkeypatch.setattr(installed, "FOLDER", tmp_path)
    with pytest.raises(ValueError, match=r"changed surveyed physics: .*zeong/rig.json"):
        installed.published(key)


def test_no_automatic_site_or_learning_fallback():
    with pytest.raises(ValueError, match="unknown"):
        assemble("zaku", ports={"shoulder_aft_l": 1})
    with pytest.raises(ValueError, match="unknown"):
        assemble("zeong", ports={"back_l": 1})
    z = assemble("zaku", limbs={"right_leg": "missing"}).vehicle()
    assert set(z.names) == {"main_l", "main_r", "sole1_l"}
    assert set(assemble("zaku", limbs={"left_leg": "missing"}).vehicle().names) == {
        "main_l",
        "main_r",
        "sole1_r",
    }
    with pytest.raises(ValueError, match="calibration changed"):
        load_bank("local")


@pytest.mark.parametrize("key", ("rx78", "zaku"))
def test_backpack_has_two_actual_axes_and_a_moving_application_point(key):
    q = Request.parse(dict(state=dict(vehicle=key)))
    r = q.craft.vehicle()
    d = MainDrive(r, q.nozzle_axes)
    assert not d.enabled().any()
    d.start = d.end = d.home.copy()
    d.end[:, 1] = [-0.024, 0.024]
    assert d.enabled().all()
    n = d.set_at(1)
    positions = d.sites(n)
    assert np.all(n[:, 0] > 0.2) and n[0, 1] * n[1, 1] < 0
    np.testing.assert_allclose(d.coordinates(n), d.end, atol=1e-12)
    np.testing.assert_allclose(
        np.linalg.norm(positions - d.pivot, axis=1), np.linalg.norm(d.offset, axis=1)
    )
    x = r.at(q.craft.q)
    np.testing.assert_allclose(x.r[d.ids], positions, atol=1e-10)
    np.testing.assert_allclose(x.n[d.ids], n, atol=1e-10)
    assert np.linalg.norm(positions - d.rest) > 0.01
    with pytest.raises(ValueError, match="travel"):
        Request.parse(dict(state=dict(vehicle=key, nozzle_axes={"main_l": [1, 0, 0]})))


@mesh_only
def test_louvres_are_actually_mounted_and_rechecked():
    ctrl = Feedback(dict(state=dict(vehicle="zeong")))
    rig = ctrl.rig
    drive = rig.swivel
    ids = drive.ids[drive.hand]
    assert len(ids) == 8 and not rig.aux[ids].any()
    assert np.all(rig.caps[ids] == CAP)
    assert rig.data["independent_N"] == dict(hand_l=4 * CAP, hand_r=4 * CAP)
    np.testing.assert_allclose(np.rad2deg(drive.rate[drive.hand]), Experiment().slew)
    np.testing.assert_allclose(drive.half[drive.hand], Experiment().gimbal)
    drive.start = drive.end = drive.home.copy()
    axes = drive.set_at(1)
    x = rig.at(ctrl.craft.q)
    mask = ctrl.geometry.shadow(rig.d, rig.usable)
    assert set(np.array(rig.names)[mask]) == {"hand_2_l", "hand_3_l", "hand_1_r", "hand_2_r"}
    record = ctrl.craft.audit(
        [ctrl.craft.q], rig.usable, steering={i: n[None] for i, n in zip(drive.ids, axes, strict=True)}
    )
    assert set(record["plume"]) == {k + "/mesh" for k in np.array(rig.names)[mask]}
    turn = ctrl.craft.q.copy()
    turn[0] += 0.3
    assert np.linalg.norm(rig.at(turn).n[ids] - x.n[ids]) > 0.1
    partial = Feedback(dict(state=dict(vehicle="zeong", limbs=dict(left_arm="missing"))))
    assert len(partial.rig.swivel.hand) == 4 and partial.rig.ng == 13


@pytest.mark.parametrize("key", CHOICES)
def test_equipment_costs_mass_once_without_growing_any_valves(key):
    states = []
    for held in CHOICES[key]:
        state = dict(vehicle=key, loadout=held)
        if key == "rx78":
            state.update(left_shield_kg=3000)
        job = Request.parse(dict(state=state))
        assert job.export()["state"]["loadout"] == held
        r = Request.parse(job.export()).craft.vehicle()
        assert r.mass == pytest.approx(64750 if key == "rx78" else 77500)
        assert set(r.names) == set(ALLOWED[key].split())
        states.append(r.at(job.craft.q).c.copy())
        assert r.d.ncon == 0
    assert np.linalg.norm(states[0] - states[1]) > 0.1
    with pytest.raises(ValueError, match="missing"):
        assemble(key, limbs={"right_arm": "missing"}, loadout=CHOICES[key][0], physical=True)
    with pytest.raises(ValueError, match="loadout"):
        assemble(key, loadout=CHOICES[key][0], right_hand={"item": "rifle", "mass_kg": 1})


@mesh_only
def test_waist_exception_is_specific_to_the_rifle_and_bells():
    for held in ("rifle", "saber"):
        for plate in (False, True):
            state = dict(vehicle="rx78", loadout=held)
            if plate:
                state["left_shield_kg"] = 3000
            ctrl = Feedback(dict(state=state))
            r = ctrl.rig
            d = r.swivel
            d.start = d.end = d.home
            d.set_at(1)
            r.at(ctrl.craft.q)
            assert bool(ctrl.geometry.waist) == (held == "saber")
            shadow = ctrl.geometry.shadow(r.d, r.usable)
            assert not shadow[r.main].any()
            assert shadow[r.names.index("shoulder_fore_l")] == plate
            assert r.mass == pytest.approx(61750 + 3000 * int(plate))


@pytest.mark.parametrize(
    "state,mass",
    [
        ({"loadout": "launcher"}, 77500),
        ({"right_hand": {"item": "launcher", "mass_kg": 1500}}, 76000),
    ],
)
def test_shoulder_carry_has_forward_bore_and_top_magazine_in_mujoco(state, mass):
    c = assemble("zaku", physical=True, **state)
    item = equipment("zaku")["items"]["launcher"]
    r = c.vehicle()
    r.at(c.q)
    assert r.mass == pytest.approx(mass)
    assert not r.d.ncon
    assert len(r.names) == 4
    p, rot = fk(c.plant.joints, c.q)["fore_r"]
    grip = p + rot @ item["held_m"]
    axes = rot @ item["held_axis"]
    np.testing.assert_allclose(axes, np.eye(3), atol=1e-12)
    xyz = {name: axes @ item["landmarks"][str(i)] for name, i in item["markers"].items()}
    assert xyz["muzzle"][0] > 8 and xyz["rear"][0] < -6
    assert xyz["magazine"][0] < -3 and xyz["magazine"][2] > 4
    assert len(item["boxes"]) == 6
    for i, box in enumerate(item["boxes"], 1):
        geom = r.d.geom(f"collision_fore_r_{i}")
        np.testing.assert_allclose(geom.xpos, grip + axes @ box["center"], atol=1e-9)
        np.testing.assert_allclose(geom.xmat.reshape(3, 3), axes, atol=1e-10)


@mesh_only
def test_original_launcher_surface_clears_the_shoulder_guard():
    from ambac.twin.clearance import obj
    from ambac.twin.ms_aperture import gap, transform
    from ambac.twin.ms_trim_mesh import mesh
    from ambac.twin.surfaces import attachments

    original = shoulder.measure(UNPACKED)
    item = equipment("zaku")["items"]["launcher"]
    assert original["landmarks"] == item["landmarks"]
    assert original["boxes"] == item["boxes"]
    c = assemble("zaku", loadout="launcher", physical=True)
    pose = fk(c.plant.joints, c.q)
    v, f, labels, _ = mesh(UNPACKED, "zaku")
    guard = obj(v - c.plant.pivots["shoulder_r"], f[(labels[f] == 43).all(axis=1)])
    transform(guard, *pose["upper_r"])
    gun = obj(*attachments(UNPACKED, "zaku")["launcher"])
    x, a = pose["fore_r"]
    transform(gun, x + a @ item["held_m"], a @ item["held_axis"])
    assert 0.03 < gap(guard, gun) < 0.05


@pytest.mark.parametrize("key", ("rx78", "zaku"))
def test_exchange_is_continuous_and_both_racks_are_reachable(key):
    from scipy.spatial.transform import Rotation

    p = installed.published(key)
    kit = equipment(key)
    program = kit["transfer"]
    a, b, c = program["phases"]
    assert program["hz"] == 120
    assert program["ticks"] == a["ticks"] + b["ticks"] + c["ticks"]
    for leg in (a, b, c):
        t = np.array(leg["samples"]) / program["hz"]
        q, v = (np.asarray(leg[field]) for field in ("angles", "rates"))
        assert t[0] == 0 and np.all(np.diff(t) > 0)
        np.testing.assert_allclose(v[[0, -1]], 0, atol=1e-12)
        np.testing.assert_allclose(
            np.diff(q, axis=0), np.diff(t)[:, None] * (v[:-1] + v[1:]) / 2, atol=1e-12
        )
        for j, joint in enumerate(p.joints[4:8]):
            assert np.abs(v[:, j]).max() <= joint.speed
            assert joint.range[0] <= min(q[:, j]) <= max(q[:, j]) <= joint.range[1]
    for item_name, leg, dock, reach in [(kit["order"][0], a, -1, 0), (kit["order"][1], c, 0, -1)]:
        item = kit["items"][item_name]
        q = leg["angles"][dock]
        r = Rotation.from_euler("ZYX", q[4:])
        fore, axis = fk(p.joints[4:8], np.array(q[:4]))["fore_r"]
        wrist = np.asarray(kit["wrist_m"])
        hand = fore + axis @ wrist
        other = b["angles"][reach]
        np.testing.assert_allclose(other[:4], q[:4], atol=1e-12)
        grip = Rotation.from_euler("ZYX", other[4:])
        np.testing.assert_allclose(
            hand + grip.apply(kit["anchor_m"] - wrist), item["rack_m"], atol=1e-8, rtol=0
        )
        np.testing.assert_allclose(r.as_matrix(), item["rack_axis"], atol=1e-10, rtol=0)
        if item_name == "launcher":
            r = r * Rotation.from_euler("y", -90, degrees=True)
        assert (r.inv() * grip).magnitude() < 1e-9


@pytest.mark.parametrize("field", ["ports", "survey_sha256", "urdf_sha256", "installation"])
def test_replay_rejects_incompatible_calibration_before_loading_frames(tmp_path, field):
    from ambac.twin.export import frames

    p = installed.published("zaku")
    d = {k: p.data[k] for k in ["key", "installation", "survey_sha256", "urdf_sha256"]}
    d["ports"] = [jet.name for jet in p.ports]
    d[field] = d[field][::-1]
    (tmp_path / "sample.json").write_text(json.dumps(d))
    with pytest.raises(ValueError, match="Incompatible surveyed"):
        frames(tmp_path / "sample.npz")
