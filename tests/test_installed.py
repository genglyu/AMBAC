"""Bare simulation requests, measured sites, actual valve geometry and equipment."""

# ruff: noqa: E402
from hashlib import sha256
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin import installed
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
from ambac.twin.outfit import CHOICES

COUNTS = dict(rx78=10, zaku=4, ball=10, zeong=17, oggo=6)
mesh_only = pytest.mark.skipif(not UNPACKED.exists(), reason="Requires the local measured GLBs")


@pytest.mark.parametrize("key", COUNTS)
def test_simulator_reads_committed_sites_only(key):
    plant = assemble(key).plant
    request = Request.parse(dict(state=dict(vehicle=key)))
    agent = calibrated(key)
    path = FOLDER / key / (key + ".urdf")
    model = mj.MjModel.from_xml_path(str(path.with_suffix(".xml")))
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
