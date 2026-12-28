"""Independent reconstruction of the separated hand and the installed physical rigs."""

# ruff: noqa: E402
import json
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.condition import assemble
from ambac.twin.ms_model import FOLDER, PROFILES
from ambac.twin.ms_module import trim
from ambac.twin.ms_pod_control import solve

ROOT = FOLDER / "module"


def record(name):
    return json.loads((ROOT / f"{name}.json").read_text())


def test_reset_physical_models_at_prepared_pose_with_active_pairs():
    assert len(PROFILES) == 19
    for name in PROFILES:
        c = assemble(name, physical=True)
        m = mj.MjModel.from_xml_path(str(FOLDER / "plants" / name / "physical.xml"))
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        assert m.npair == c.plant.model.npair > 0
        assert d.ncon == 0, name
        np.testing.assert_allclose(d.qpos[7:], c.q, atol=1e-10)
        ref = c.vehicle("native")
        ref.at(c.q)
        np.testing.assert_allclose(d.xpos, ref.d.xpos, atol=1e-8)
        np.testing.assert_allclose(d.site_xpos, ref.d.site_xpos, atol=1e-8)
        # Rest with zero input in vacuum. No hidden spring towards the T pose.
        mj.mj_step(m, d, nstep=10)
        np.testing.assert_allclose(d.qvel, 0, atol=1e-10)


@pytest.mark.parametrize("side", list("lr"))
def test_urdf_motor_wrench_and_nonnegative_trim(side):
    unit = record("plants/unit_" + side)
    urdf = ET.parse(ROOT / "plants" / f"unit_{side}.urdf")
    B = np.array(unit["wrench_local_per_N"])
    assert B.shape == (6, 4) and np.linalg.matrix_rank(B, tol=1e-8) == 3
    assert np.linalg.matrix_rank(B[3:], tol=1e-8) == 2
    for i, name in enumerate(unit["port_names"]):
        joint = urdf.find(f"joint[@name='mount_{name}']")
        origin = joint.find("origin")
        p = np.fromstring(origin.get("xyz"), sep=" ")
        f = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")).as_matrix()[:, 2]
        np.testing.assert_allclose(B[:, i], np.r_[f, np.cross(p, f)], atol=1e-11)
        allowed = np.arange(4) != i
        v = trim(B, allowed)
        if v is None:
            assert unit["trim_without"][name] is None
        else:
            assert v[i] == 0 and v.min() >= 0
            np.testing.assert_allclose(B @ v, np.r_[B[:3, 0], 0, 0, 0], atol=1e-9)
    assert np.linalg.norm(B[3:].mean(axis=1)) > 0.01
    np.testing.assert_allclose(B @ trim(B), np.r_[B[:3, 0], 0, 0, 0], atol=1e-9)
    assert trim(B, [False, False, False, True]) is None
    assert not solve(unit, np.zeros(3)).any()
    with pytest.raises(ValueError):
        solve(unit, np.zeros(3), stages=1)


@pytest.mark.parametrize("side", list("lr"))
def test_mjcf_replays_each_physical_motor_at_its_published_site(side):
    m = mj.MjModel.from_xml_path(str(ROOT / "plants" / f"unit_{side}.xml"))
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key("released").id)
    unit = record("plants/unit_" + side)
    assert m.nu == 4 and list(m.actuator_ctrlrange[:, 1]) == [20000] * 4
    assert [m.actuator(i).name for i in range(4)] == unit["port_names"]
    with np.load(ROOT / "coordinated_lr" / "combined.npz") as z:
        t = z["t"]
        dt = m.opt.timestep
        np.testing.assert_allclose(np.diff(t), dt, atol=1e-12)
        commands = z["forces_" + side]
        blocked = z["masked_" + side]
        assert not commands[blocked].any() and not commands[:-1][blocked[1:]].any()
        assert not commands[t >= 11.6].any() and t[-1] == pytest.approx(13.6)
        at = round(2 / dt)
        assert list(blocked[at]) == [True, True, True, False]
        np.testing.assert_allclose(commands[at : round(2.4 / dt)].sum(0) * dt, [0, 0, 0, 5000])
        assert not np.any((np.flatnonzero(np.diff(commands, axis=0).any(axis=1)) + 1) % 4)
        poses, rates = [], []
        for u in commands:
            poses.append(d.qpos.copy())
            rates.append(d.qvel.copy())
            d.ctrl[:] = u
            mj.mj_step(m, d)
        np.testing.assert_allclose(poses, z["pod_" + side], atol=1e-10, rtol=1e-11)
        np.testing.assert_allclose(rates, z["vel_" + side], atol=1e-10, rtol=1e-11)
        omega = z["vel_" + side][:, 3:]
        R = Rotation.from_quat(z["pod_" + side][:, 3:], scalar_first=True)
        p = unit["mass_kg"] * z["vel_" + side][:, :3]
        h = R.apply(omega @ unit["inertia_local_kgm2"])
        E = 0.5 * ((p * z["vel_" + side][:, :3]).sum(1) + (h * R.apply(omega)).sum(1))
        b = np.column_stack((p, h, E))
        np.testing.assert_allclose(b - b[0], z["balance_" + side], rtol=0, atol=1e-5)
        assert np.max(np.linalg.norm(omega[t >= 11.6], axis=1)) < 1e-8
        assert 1.62 < np.linalg.norm(rates[-1][:3]) < 1.63


def test_hull_obstruction_contact_and_momentum_capture_are_distinct_outcomes():
    runs = {r["id"]: r for r in record("summary")}
    assert len(runs) == 16 and sum(r["passed"] for r in runs.values()) == 12
    assert sum(r["stopped"] for r in runs.values()) == 8
    assert runs["trim"]["blocked_hand"]["link"] == "hull"
    assert runs["early_4000"]["blocked_mother"] == "rcs_aux_16 rcs_aux_20"
    assert runs["early_8000"]["collision"]["link"] == "hull"
    assert runs["linear"]["passed"] and 0.05 < runs["linear"]["end_rate_deg_s"] < 0.06
    for r in runs.values():
        if not r["stopped"]:
            continue
        result = record(r["id"] + "/result")
        for v in ("primary", "refined"):
            d = result[v]
            assert d["geometry_ok"] and d["despun"] and not d["plume_hit_samples"]
            assert d["complete"] and d["min_gap_m"] > 0 and not d["first_hit"] and not d["first_plume"]
            assert max(d["P_error_Ns"], d["H_error_Nms"], d["work_error_J"]) < 1e-4
            for q in d["units"].values():
                assert q["hold_s"] == 2 and max(q["hold_rate_deg_s"], q["hold_drift_deg"]) <= 0.001


def test_fixed_replay_retarget_and_retiming_with_matched_seat_impulse():
    runs = record("transfer")
    assert len(runs) == 15
    for mode, valid, stopped in [("replay", 3, 0), ("solve", 3, 3), ("wait", 5, 5)]:
        group = [r for r in runs if r["strategy"] == mode]
        assert len(group) == 5 and sum(r["passed"] for r in group) == valid
        assert sum(r["stopped"] for r in group) == stopped
        for r in group:
            split = record(r["id"] + "/release")
            for s, unit in split["units"].items():
                src = record("plants/unit_" + s)
                assert unit["mass_kg"] == src["mass_kg"]
                np.testing.assert_allclose(unit["applied_Ns"], src["applied_Ns"])
                np.testing.assert_allclose(unit["com_m"], src["com_m"])
                np.testing.assert_allclose(
                    np.array(unit["omega_world_deg_s"]) * r["inertia_scale"][s], src["omega_world_deg_s"]
                )
            if not r["passed"]:
                assert r["blocked_hand"]["time_s"] == 8 and r["blocked_hand"]["link"] == "hull"
            elif mode == "replay":
                with (
                    np.load(ROOT / r["id"] / "combined.npz") as z,
                    np.load(ROOT / "coordinated_lr" / "combined.npz") as base,
                ):
                    for s in "lr":
                        np.testing.assert_array_equal(z["forces_" + s], base["forces_" + s])


def test_pulse_identification_rejects_unobservable_or_inconsistent_data():
    from ambac.twin.ms_pod_observer import identify

    nominal = record("plants/unit_l")
    q = np.tile([1.0, 0.0, 0.0, 0.0], (11, 1))
    w = np.zeros((11, 3))
    command = [0, 0, 0, 12500]
    with pytest.raises(ValueError, match="excitation"):
        identify(nominal, q, w, command)
    w[-1, 2] = 0.1
    with pytest.raises(ValueError, match="incompatible"):
        identify(nominal, q, w, command)
    with pytest.raises(ValueError, match="11 observations"):
        identify(nominal, q[:-1], w, command)


def test_estimate_and_first_clear_trigger_using_only_causal_prefixes():
    from ambac.twin.ms_pod_observer import TICK, gate, identify

    observed = record("observed/summary")
    assert len(observed) == 18 and sum(r["sample"] == "new" for r in observed) == 12
    for data in observed:
        file = "observed/" + data["id"]
        row = record(file + "/result")
        assert row["primary"]["brake_s"] == row["refined"]["brake_s"]
        assert data["passed"] and data["clear"] and data["error_max"] < 1e-7
        with np.load(ROOT / file / "combined.npz") as z:
            step = round(TICK / z["t"][1])
            on = round(2 / z["t"][1])
            end = round(2.4 / z["t"][1])
            first = round(data["brake_s"] / z["t"][1])
            for s in "lr":
                nominal = record("plants/unit_" + s)
                q = z["pod_" + s][on : end + 1 : step, 3:]
                v = z["vel_" + s][on : end + 1 : step, 3:]
                observed_scale = identify(nominal, q, v, z["forces_" + s][on])
                assert observed_scale["scale"] == pytest.approx(data["scale"][s], abs=1e-8)
                assert not z["forces_" + s][end:first].any()
                assert not z["forces_" + s][z["t"] >= data["end_s"] + 1e-7].any()
            if data["id"] not in ("known_120", "new_11"):
                continue
            masks = {s: z["masked_" + s][: first + 1 : step] for s in "lr"}
            rates = {s: z["vel_" + s][: first + 1 : step] for s in "lr"}
            nom = {s: record("plants/unit_" + s) for s in "lr"}
            after = row["primary"]["carrier_cutoff_s"]
            estimates = row["primary"]["estimate"]
            with pytest.raises(ValueError, match="clearance"):
                gate({s: x[:-1] for s, x in masks.items()}, rates, after, nom, estimates)
            tick, brake = gate(masks, rates, after, nom, estimates)
            assert tick * TICK == data["brake_s"]
            for s in "lr":
                assert not masks[s][-6:].any()
                np.testing.assert_allclose(
                    brake[s], z["forces_" + s][first : first + 360 : 120], atol=1e-6
                )
