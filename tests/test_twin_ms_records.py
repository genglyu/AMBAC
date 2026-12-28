"""Independently inspect raw dynamics, paired trials, geometric and LP witnesses."""

import json
from collections import Counter
from pathlib import Path

import numpy as np
import pytest
from scipy.sparse import csc_matrix
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1] / "results/twin/profiles/ms"
FIVE = ("rx78", "zaku", "ball", "zeong", "oggo")


def read(path):
    return json.loads((ROOT / (path + ".json")).read_text())


def check_release(run):
    assert run["passed"] and run["coast_s"] == pytest.approx(2.0)
    assert max(run[k] for k in ("target_error_deg", "hold_rate_deg_s", "joint_drift_deg")) <= 0.001
    assert max(run["P_error_Ns"], run["H_error_Nms"]) <= 0.002
    assert run["hold_speed_m_s"] <= 0.00001 and run["hold_position_m"] <= 0.0001
    assert max(run["torque_frac"], run["jet_frac"]) <= 1.00001


def test_site_ledger_distinguishes_reference_proposed_and_measured_hardware():
    sites = read("sites")
    valves = read("valves")
    assert len(sites) == 125 and len({v["vehicle"] for v in sites}) == 19
    assert len({(r["vehicle"], r["name"]) for r in valves}) == len(valves)
    primary = {k + "_ms" for k in FIVE}
    metadata = {(v["vehicle"], v["name"]): v for v in valves}
    measured = [r for r in sites if r["vehicle"] in primary]
    assert len(measured) == 38
    assert Counter(metadata[r["vehicle"], r["port"]]["evidence"] for r in measured) == dict(
        rim=22, candidate=8, module=8
    )
    for row in sites:
        v = metadata[row["vehicle"], row["port"]]
        assert v["link"] == row["link"] and v["bone"] == row["bone"]
        assert row["misregistration_m"] < 1e-5
        if v["evidence"] == "module":
            assert not v["available_at_rest"] and v["maximum_N"] == 0
        for prefix in ["ready_m_", "moment_per_N_"]:
            for axis in "xyz":
                assert v[prefix + axis] == pytest.approx(row[prefix + axis])
    raw = read("preflight")
    assert Counter(v["stage"] for v in raw) == dict(initial=147, calibrated=147)
    assert len([r for r in raw if not r["admitted"]]) == 5
    assert all(r["vehicle"] == "rx78_ms_box" and r["depth_mm"] > 20 for r in raw if not r["admitted"])


def test_standalone_glb_has_a_rigid_hand_child_on_each_elbow():
    rows = read("native_glb_checks")
    assert len(rows) == 2 and {r["side"] for r in rows} == {"l", "r"}
    for r in rows:
        i = 15 if r["side"] == "l" else 25
        assert r["parent"] == f"Bone_{i}" and r["child"] == f"Bone_{i + 1}"
        assert r["sha256"] == read("mount")["sha256"] and r["corners"] == 16
        assert r["ready_error_m"] < 2e-6
        assert r["local_rotation_rad"] == 0.8 and r["max_displacement_m"] > 1
        assert max(r["rigid_error_m"], r["opposite_drift_m"]) < 1e-9


def test_assembled_skin_in_the_browser_and_in_motion():
    mount = read("mount")
    assert mount["vertices"] == 22971 and mount["vertex_error_max_m"] < 2e-6
    clearance = read("hand_clearance")
    assert {(r["id"], r["side"]) for r in clearance if r["hull_overlap"]} == {
        ("datum", "l"),
        ("datum", "r"),
        ("zeong_fresh_032", "l"),
    }
    assert min(r["skin_gap_m"] for r in clearance if r["id"] == "ready") > 0.49
    required = {
        f"{key} {scene}"
        for key in FIVE
        for scene in ("ready", "overlay", "zero", "shape", "exit", "impact")
    }
    required |= {
        "rx78 aimed",
        "zaku aimed",
        "zeong docked",
        "zeong right hand",
        "zeong raw",
        "zeong apart",
        "zeong mounted",
        "zeong unit thrust",
        "zeong unit braking",
        "zeong final braking",
    }
    required |= {
        f"zeong {pose}{suffix}"
        for pose in ("free_l", "free_r", "free_lr", "free_lr_power")
        for suffix in ("", " withdrawal", " separated", " separated overlay")
    }
    for checks, additional in [
        ("view_checks", {"rebaked mounted", "rebaked to raw", "rebaked one hand", "rebaked exit"}),
        ("private_checks", {"zeong private startup"}),
    ]:
        rows = read(checks)
        assert Counter(r["label"] for r in rows) == Counter(required | additional)
        assert max(r["peak_m"] for r in rows) < 0.001
        for r in rows:
            if r["label"].startswith(("zeong", "rebaked")):
                assert r["hand_vertices"] == 32 and r["hand_residual_m"] < 2e-6
    old = read("hand_motion_initial")
    assert sum(r["hull_touches"] > 0 for r in old) == 8
    trace = read("hand_motion") + read("staged_motion")
    assert len(trace) == 49 and sum(r["port_samples"] for r in trace) == 327348
    assert {r["side"] for r in trace} == {"l", "r"}
    for r in trace:
        assert r["port_samples"] == 4 * r["samples"]
        assert max(r["centre_error_m"], r["axis_error"]) < 1.0e-8
        assert r["min_hull_gap_m"] > 0.047 and r["hull_touches"] == r["other_arm_touches"] == 0


def test_paired_banks_and_recovery_clocks():
    denominators = dict(
        legacy=(141, 142),
        ports=(141, 142),
        full=(139, 142),
        corrected=(142, 142),
        corrected_old=(141, 142),
        corrected_ports=(141, 142),
        matched=(130, 147),
        corrected_matched=(130, 147),
        steered=(58, 58),
        slewing=(58, 58),
        drums=(28, 28),
        corrected_arm_box=(28, 28),
    )
    old = read("../recovery/feedback/standard") + read("../recovery/feedback/probe")
    issued = {r["id"]: r for r in old}
    expected = {k for k in issued if not k.endswith("_drift_rcs")}
    outcomes = {r["variant"]: r for r in read("outcomes") if r["family"] == "all"}
    for label, counts in denominators.items():
        rows = read("transfer/" + label)
        assert (sum(r["passed"] for r in rows), len(rows)) == counts
        assert (outcomes[label]["passed"], outcomes[label]["total"]) == counts
        if counts[1] == 142:
            assert {r["id"] for r in rows} == expected
        for r in rows:
            name = r["id"]
            folder = "transfer/" + label + "/" + name
            if r["passed"]:
                assert r["supply"] == (issued[name]["supply"] if counts[1] == 147 else "native")
                assert r["valve"] == issued[name]["valve"]
                assert (
                    max(
                        r["target_error_deg"],
                        r["half_error_deg"],
                        r["half_spin_deg_s"],
                        r["half_drift_deg"],
                    )
                    <= 0.001
                )
                assert max(r["half_P_error_Ns"], r["half_H_error_Nms"]) <= 0.002
                if label == "corrected":
                    for run in ("feedback", "refined"):
                        info = read(folder + "/" + run)
                        check_release(info)
                        assert info["cutoff_s"] == r["cutoff_s"]
                    original = "../recovery/feedback/" + name
                    assert read(folder + "/disable") == read(original + "/disable")
                    a, b = (read(k + "/input") for k in (folder, original))
                    assert a["state"] == b["state"] | {"vehicle": r["family"] + "_ms"}
                    assert a.get("goal") == b.get("goal")
                if label == "slewing":
                    assert r["main_release_s"] == dict(rx78=0.48, zaku=0.4)[r["family"]]
                    if (ROOT / folder / "flight.npz").exists():
                        data = read(folder + "/feedback")
                        main = [j for j, k in enumerate(data["port_names"]) if k.startswith("main_")]
                        with np.load(ROOT / folder / "flight.npz") as z:
                            assert (
                                main and not z["u"][z["t"] < r["main_release_s"] - 1.0e-7][:, main].any()
                            )
            else:
                assert r["reason"] and r["family"] == "ball"
    assert {r["id"] for r in read("transfer/full") if not r["passed"]} == {
        "ball_intact",
        "ball_intact_moving",
        "ball_probe_003",
    }
    assert sum(r["reserve_retries"] for r in read("transfer/corrected")) == 2
    timing = read("timing")
    assert timing["calls"] == timing["repetitions"] * sum(
        r["ticks"] for r in read("transfer/corrected") if r["group"] == "matched"
    )
    assert timing["percentiles_ms"]["50"] > 0


def test_holdout_failure_accounting_and_derating():
    rows = []
    for folder, start in [("holdout", 20), ("validation", 40)]:
        series = read(folder + "/summary")
        assert {(r["family"], r["stream"]) for r in series} == {
            (k, i) for k in FIVE for i in range(start, start + 20)
        }
        rows += series
        for r in series:
            path = folder + "/" + r["id"]
            cmd = read(path + "/input")
            assert all(0.7 <= v <= 1 for v in cmd["state"]["ports"].values())
            event = read(path + "/disable")
            assert bool(event) == (r["valve_group"] != "none")
            if event:
                assert set(event) == {"1.6"}
            if r["passed"]:
                check_release(read(path + "/refined"))
    assert Counter(r["valve_group"] for r in rows) == dict(main=50, rcs=100, none=50)
    assert {r["id"] for r in rows if not r["passed"]} == {"zeong_fresh_032", "zaku_fresh_035"}
    recover = read("followup/summary")
    assert {r["id"] for r in recover if r["passed"]} == {"zaku_fresh_035", "ball_probe_015"}
    assert all(r["cutoff_s"] > 45.0 for r in recover if r["passed"])


def test_stroke_transfer_preserves_curves_but_requires_fresh_dynamics():
    assert sum(r["passed"] and r["mode"] == "resolved" for r in read("ambac/summary")) == 114
    rows = read("ambac/guarded_summary")
    assert len(rows) == 4 * 135
    assert Counter(r["mode"] for r in rows if r["passed"]) == dict(legacy=135, ports=135, resolved=135)
    assert sum(r["reason"].startswith("forward:") and r["mode"] == "replay" for r in rows) == 65
    for r in rows:
        if r["passed"]:
            assert r["fuel_kg"] == r["half_fuel_kg"] == 0.0
            assert (
                max(r["error_deg"], r["half_error_deg"], r["spin_deg_s"], r["half_spin_deg_s"]) <= 0.001
            )
            assert (
                max(r[k] for k in ["P_error_Ns", "H_error_Nms", "half_H_error_Nms", "half_P_error_Ns"])
                <= 0.002
            )
            assert r["coast_s"] == pytest.approx(2.0)
    for k in FIVE:
        path = ROOT / "ambac/guarded"
        with (
            np.load(path / f"{k}_30_08_legacy.npz") as a,
            np.load(path / f"{k}_30_08_ports.npz") as b,
            np.load(path / f"{k}_30_08_resolved.npz") as z,
        ):
            for field in ["q_cmd", "qpos", "qvel", "H"]:
                np.testing.assert_allclose(a[field], b[field], atol=1.0e-9)
            assert not z["u"].any()
            end = z["t"][-1] - 2.0
            release = z["t"] > end + 1.0e-6
            assert not z["tau"][release].any()
            target = Rotation.from_rotvec(np.array([-1, 1, 1]) * np.deg2rad(30) / np.sqrt(3.0))
            error = target.inv() * Rotation.from_quat(z["qpos"][release, 3:7], scalar_first=True)
            assert max(np.degrees(error.magnitude())) <= 0.001
            assert np.max(abs(z["H"] - z["H"][0])) < 0.002
            assert np.max(abs(z["com"] - z["com"][0])) < 1.0e-6


def test_acceleration_sphere_and_limits():
    data = read("envelope/summary")
    assert len(data) == 22
    with np.load(ROOT / "envelope/grid.npz") as z:
        assert z["direction"].shape == (2562, 3) and z["triangles"].shape == (5120, 3)
        np.testing.assert_allclose(np.linalg.norm(z["direction"], axis=1), 1.0)
        weights = z["weight"]
        assert min(weights) > 0
    for r in data:
        for suffix in ["", "_neutral"]:
            base = "envelope/solutions/" + r["name"] + suffix
            with np.load(ROOT / (base + ".npz")) as z:
                a = z["accelerations"]
                assert a.shape == (2562,) and min(a) >= 0
                assert np.average(a, weights=weights) == pytest.approx(r["mean_m_s2" + suffix])
                assert min(a) >= r["min_m_s2" + suffix] - 1e-6
                assert max(a) <= r["upper_m_s2" + suffix] + 1e-6
                assert r["max_m_s2" + suffix] <= r["upper_m_s2" + suffix] + 1e-6
                assert r["upper_m_s2" + suffix] - r["max_m_s2" + suffix] < 0.0002
            tests = read(base)["tests"]
            assert len(tests) == 8 and max(v["error_m_s"] for v in tests.values()) < 1.0e-5
        assert r["mean_m_s2_neutral"] <= r["mean_m_s2"] + 1.0e-6
    fixed = {(r["name"], r["mode"]): r for r in read("envelope/signed")}
    for k in FIVE:
        record = fixed[k + "_ms", "native"]
        assert record["translation"] == record["rotation"] == 26
    ball = fixed["ball_ms", "rcs"]
    assert (ball["rank"], ball["translation"], ball["rotation"]) == (6, 14, 13)


def test_gate_departure_constraints_and_measured_exhaust_surfaces():
    rows = read("departures/summary")
    assert sum(r["passed"] for r in rows) == 8
    for r in rows:
        if not r["passed"]:
            continue
        data = read("departures/" + r["case"])
        for m in (data["primary"], data["refined"]):
            assert m["passed"]
            assert m["gate_position_error_m"] <= 1.0e-4 and m["gate_speed_error_m_s"] <= 1.0e-5
            assert max(m["jet_frac"], m["speed_frac"], m["torque_frac"]) < 1.00001
            assert max(m["hold_rate_deg_s"], m["hold_error_deg"], m["joint_drift_deg"]) <= 0.001
            assert m["drift_s"] == pytest.approx(2.0)
            c = m["exit_course"]
            assert c["radius_normal_m_s2"] * c["min_radius_m"] == pytest.approx(
                c["radius_speed_m_s"] ** 2
            )
            assert c["radius_normal_m_s2"] <= c["normal_accel_m_s2"]
        if r["case"] in FIVE:
            assert r["total_s"] == pytest.approx(25.2)
            assert r["exit_m_s"] == pytest.approx(r["half_exit_m_s"], abs=1.0e-4)
            with np.load(ROOT / "departures" / (r["case"] + ".npz")) as z:
                i = int(np.argmin(abs(z["t"] - 11.2)))
                np.testing.assert_allclose(z["com"][i] - z["com"][0], [-60, 0, 0], atol=0.0001)
                np.testing.assert_allclose(z["velocity"][i], [-24, 0, 0], atol=0.00001)
                assert not z["u"][z["t"] > 25.21].any()
                assert np.linalg.norm(z["velocity"][-1]) == pytest.approx(r["exit_m_s"], rel=1e-6)
                # Independently project out tangential acceleration every 40 ms.
                t = z["t"]
                interval = 0.04
                idx = np.rint(np.linspace(11.2, 23.2, 301) / t[1]).astype(int)
                v = z["velocity"][idx]
                u = (v[:-1] + v[1:]) / 2
                speed = np.linalg.norm(u, axis=1)
                tangent = u / speed[:, None]
                accel = np.diff(v, axis=0) / interval
                transverse = accel - tangent * np.sum(accel * tangent, axis=1, keepdims=True)
                normal = np.linalg.norm(transverse, axis=1)
                k = np.argmax(normal / speed**2)
                assert r["radius_time_s"] == pytest.approx(t[idx[k]] + interval / 2)
                assert r["lateral_at_radius_m_s2"] == pytest.approx(normal[k])
                assert r["lateral_m_s2"] == pytest.approx(normal.max())
                assert r["lateral_peak_time_s"] == pytest.approx(t[idx[normal.argmax()]] + interval / 2)
                assert r["lateral_m_s2"] > r["lateral_at_radius_m_s2"]
    exhaust = read("departures/exhaust")
    flange = [r for r in exhaust if r["test"] == "flange"]
    assert sum(r["fired"] for r in flange) == 43590 and sum(r["hits"] for r in flange) == 0
    assert sum(r["hits"] for r in exhaust if r["test"] == "site") > 0
    assert not any(r["other_hits"] for r in exhaust)


@pytest.mark.parametrize("name", ["ball_no_steer", "ball_straight", "zaku_negative"])
def test_recompute_finite_lp_separation_bound(name):
    folder = "departures/certificates/" + name
    record = read(folder)
    with np.load(ROOT / (folder + ".npz")) as d:
        A = csc_matrix((d["data"], d["indices"], d["indptr"]), shape=tuple(d["shape"]))
        z, extent = d["z"], d["extent"]
        assert min(z[int(d["eq"]) :]) >= 0 and min(extent) >= 0 and np.isfinite(extent).all()
        lower = -float(np.abs(A.T @ z) @ extent)
        upper = float(d["b"] @ z)
        assert lower > upper + 1.0e-4
        assert lower - upper == pytest.approx(record["separation"])


def test_ms_impulses_limb_damage_and_damping_are_not_silent_constraints():
    contacts = read("contacts/summary")
    assert len(contacts) == 14 and {r["id"] for r in contacts if r["rated_speed_exceeded"]} == {
        "zaku_ms_leg_28"
    }
    for r in contacts:
        assert r["passed"] and min(r["normal_Ns"], r["passive_normal_Ns"]) > 0
        assert min(r["extra_parent_left_Ns"], r["extra_parent_right_Ns"]) > 0
        assert max(r["max_subtree_P_error_Ns"], r["max_subtree_H_error_Nms"]) <= 0.002
        assert abs(r["normal_Ns"] / r["half_normal_Ns"] - 1) < 0.001
    pure = read("contacts/ambac/summary")
    assert len(pure) == 14
    for r in pure:
        assert r["passed"] and r["fuel_kg"] == 0 and r["initial_H_Nms"] <= 0.002
        assert r["normal_Ns"] > 0 and r["half_normal_Ns"] > 0
        assert r["initial_energy_kJ"] + r["work_kJ"] == pytest.approx(
            r["motor_absorbed_kJ"] + r["contact_loss_kJ"], abs=0.0005
        )
    events = read("events/summary")
    assert len(events) == 22 and sum(r["rated_speed_exceeded"] for r in events) == 4
    for r in events:
        assert r["passed"]
        assert (
            max(r[k] for k in ("incident_P_error_Ns", "incident_H_error_Nms", "incident_energy_error_J"))
            <= 1.0e-4
        )
        assert (r["detached_kg"] > 0) == (r["mode"] in ("both", "leg", "lost"))
    failed = read("passive/summary")
    assert len(failed) == 32 and Counter(
        r["mode"] for r in failed if r["passed"] and r["half_passed"]
    ) == dict(free=2, coast=4, damped=7, momentum=6)
    assert {r["id"] for r in failed if r["passed"] != r["half_passed"]} == {"zeong_ms_elbow_l_momentum"}
    assert all(r["max_motor_Nm"] == r["half_max_motor_Nm"] == 0 for r in failed)


def test_separation_geometry_is_checked_independently_of_carrier_recovery():
    rows = read("release/summary")
    assert len(rows) == 14 and all(r["passed"] for r in rows)
    direct = read("separation/recorded")
    assert len(direct) == 12
    for r in direct:
        assert not r["clear"] and not r["half_clear"]
        for prefix in ("", "half_"):
            hit = r[prefix + "first_hit"]
            assert hit["link"] == "fore_" + hit["side"]
            assert not r[prefix + "clear_time_s"] and hit["time_s"] <= 0.58
    for label, counts in dict(
        braced=(3, 3), paired=(2, 6), delayed=(4, 6), settled=(5, 6), restored=(6, 6)
    ).items():
        records = read("separation/" + label)
        good = [r for r in records if r["clear"] and r["half_clear"]]
        assert (len(good), len(records)) == counts
        for r in records:
            attempts = read("separation/" + r["id"] + "/attempts")
            assert len(attempts) == r["attempts"]
            assert r["off"] == sorted({n for a in attempts[:-1] for n in a["plume_ports"]})
        for r in good:
            path = "separation/" + r["id"]
            e = read(path + "/release")
            assert not r["first_hit"] and not r["first_plume"]
            assert not r["half_first_hit"] and not r["half_first_plume"]
            assert set(r["sides"]) == set(e["units"]) == set(r["clear_time_s"])
            assert (
                max(
                    e[k]
                    for k in [
                        "P_error_Ns",
                        "H_error_Nms",
                        "energy_error_J",
                        "coast_P_error_Ns",
                        "coast_H_error_Nms",
                    ]
                )
                < 1.0e-5
            )
            assert e["before_kg"] == pytest.approx(
                e["after_kg"] + sum(p["mass_kg"] for p in e["units"].values())
            )
            for side, unit in e["units"].items():
                assert unit["rank"] == 3 and len(unit["port_names"]) == 4
                assert np.linalg.norm(unit["applied_Ns"]) == pytest.approx(8000)
                assert r["clear_time_s"][side] <= r["dwell_s"]
            if label in ("settled", "restored"):
                prior = ("separation/" if label == "restored" else "release/") + r["prior"]
                assert e["latch"]["starting_state"] == read(prior + "/next_state")
                a = read(prior + "/feedback")
                assert r["total_elapsed_s"] == pytest.approx(
                    a["cutoff_s"] + 2.0 + r["dwell_s"] + r["cutoff_s"]
                )
                assert r["total_fuel_kg"] == pytest.approx(a["fuel_kg"] + r["fuel_kg"])
            if label == "restored":
                assert r["attempts"] == 1 and not r["off"] and r["min_gap_m"] > 0.06
            for run in ["feedback", "refined"]:
                check_release(read(path + "/" + run))
            with (
                np.load(ROOT / path / "combined.npz") as z,
                np.load(ROOT / path / "flight.npz") as carrier,
            ):
                start = round(r["dwell_s"] / 0.01)
                assert not z["u"][:start].any()
                for k in ["u", "qpos", "qvel"]:
                    np.testing.assert_array_equal(z[k][start:], carrier[k])
                for side, unit in e["units"].items():
                    assert min(z["gap_" + side]) > 0
                    xyz = z["pod_" + side][:, :3]
                    np.testing.assert_allclose(
                        xyz,
                        np.array(unit["com_m"]) + np.outer(z["t"], unit["velocity_m_s"]),
                        atol=1.0e-8,
                    )
                    axial = z["axial_" + side]
                    assert axial[0] == pytest.approx(-0.25, abs=1.0e-6)
                    assert z["t"][np.argmax(axial >= 0)] == pytest.approx(r["clear_time_s"][side])


def test_placement_uses_geometry_and_dynamics_denominators():
    out = {r["variant"]: r for r in read("placement/outcomes") if r["family"] == "all"}
    for label, passed, verified in [
        ("baseline", 36, 29),
        ("bracket", 83, 83),
        ("unmask_one", 101, 101),
        ("unmask", 106, 106),
    ]:
        r = out[label]
        assert r["passed"] == passed and r["passed_and_clear"] == verified and r["total"] == 108
        checks = read("placement/" + label + "_skin")
        assert len(checks) == 2 * passed and {a["port"] for a in checks} == {"rcs_aux_28", "rcs_aux_29"}
        assert len({a["id"] for a in checks if a["hits"]}) == passed - verified
    assert {r["id"] for r in read("followup/unmask") if r["passed"]} == {"ball_fresh_071"}
    assert not any(r["hits"] for r in read("followup/unmask_skin"))


def test_out_of_sample_arm_guidance_and_mask_change():
    for mode, expected in (("unmask", 164), ("replan", 166), ("balanced", 168)):
        rows = read("guidance/" + mode)
        assert len(rows) == 168 and sum(r["passed"] for r in rows) == expected
        independent = [r for r in rows if r["sample"] == "independent"]
        assert len(independent) == 60
        assert {int(r["id"][-3:]) for r in independent} == set(range(100, 160))
        assert sum(r["passed"] for r in independent) == dict(unmask=58, replan=59, balanced=60)[mode]
        checks = read("guidance/" + mode + "_skin")
        assert len(checks) == 2 * expected and not any(r["hits"] for r in checks)
        for r in rows:
            if not r["passed"]:
                assert "Timeout" in r["reason"]
                continue
            assert r["main_kg"] == 0 and max(r["target_error_deg"], r["half_error_deg"]) < 0.001
            assert r["cutoff_s"] <= 45 and not r["replans"] > r["rechecks"]
            assert not r["rechecks"] or r["valve"]
    focus = "ball_fresh_093"
    pair = read("guidance/balanced/" + focus + "/feedback")["posture_search"]
    decision = pair["updates"][0]
    assert pair["target_deg"]["spread_r"] == pytest.approx(6.0)
    assert decision["changed"] and not decision["prior"]["positive"]
    assert decision["disabled"] == ["rcs_aux_9"]
    assert decision["search"]["target_deg"]["spread_r"] == pytest.approx(20.0)
    assert "rcs_aux_7" in decision["search"]["after"]["ports"]
    assert "rcs_aux_9" not in decision["search"]["after"]["ports"]
    with (
        np.load(ROOT / "guidance/balanced" / focus / "flight.npz") as z,
        np.load(ROOT / "guidance/replan" / focus / "flight.npz") as other,
    ):
        for k in ("qpos", "qvel", "u", "tau"):
            np.testing.assert_allclose(z[k], other[k], atol=1.0e-9)
        j = read("guidance/balanced/" + focus + "/feedback")["port_names"].index("rcs_aux_9")
        assert not z["u"][z["t"] >= 1.6 - 1.0e-8, j].any()
