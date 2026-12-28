"""Inspect the small summaries and selected raw channels in the solver bundle."""

import json
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1] / "results/twin/profiles/recovery"
FIVE = {"rx78", "zaku", "ball", "zeong", "oggo"}


def read(path):
    return json.loads((ROOT / (path + ".json")).read_text())


def checked_hold(record):
    assert record["passed"]
    assert record["self_contact"] == "allow"
    assert record["coast_s"] == 2.0
    assert max(record[k] for k in ("target_error_deg", "hold_rate_deg_s", "joint_drift_deg")) <= 0.001
    assert record["hold_position_m"] <= 0.0001
    assert record["hold_speed_m_s"] <= 1e-5
    assert max(record["P_error_Ns"], record["H_error_Nms"]) < 0.002
    assert max(record["jet_frac"], record["torque_frac"]) <= 1.00001
    if not record["request"]["options"]["emergency"]:
        assert not record["rated_speed_exceeded"]
    contact = record["contact"]
    assert np.linalg.norm(contact["net_impulse_Ns"]) < 1e-6
    assert np.linalg.norm(contact["net_moment_Nms"]) < 1e-6
    assert sum(e["normal_Ns"] for e in contact["episodes"]) == pytest.approx(contact["normal_Ns"])
    accounted = sum(e["work_J"] for e in contact["episodes"]) + contact["limit_work_J"]
    assert accounted == pytest.approx(contact["work_J"], abs=1e-6)


def check_pair(folder, *, saved=True):
    a, b = (read(folder + "/" + name) for name in ("feedback", "refined"))
    for run in a, b:
        checked_hold(run)
    assert a["control_s"] == b["control_s"] == 0.04
    assert a["step_s"] == 2 * b["step_s"]
    assert a["cutoff_s"] == b["cutoff_s"]
    assert a["request"] == b["request"] and a["failures"] == b["failures"]
    if saved:
        with np.load(ROOT / folder / "flight.npz") as z:
            cut = int(round(a["cutoff_s"] / a["step_s"]))
            assert len(z["t"]) > cut and np.all(np.diff(z["t"]) > 0)
            assert z["t"][-1] == pytest.approx(a["time_s"] + 2)
            assert not z["u"][cut:].any() and not z["tau"][cut:].any()
            assert z["contact_Ns"][-1] == pytest.approx(a["contact"]["normal_Ns"])
            assert z["contact_work_J"][-1] == pytest.approx(a["contact"]["work_J"])
            assert np.all(np.diff(z["contact_Ns"]) >= 0)
            for j in a["passive_joints"]:
                assert not z["tau"][:, a["joint_names"].index(j)].any()
            for fail in a["failures"]:
                for valve in fail["valves"]:
                    at = int(round(fail["time_s"] / a["step_s"]))
                    assert not z["u"][at:, a["port_names"].index(valve)].any()
                    assert a["next_state"]["ports"][valve] == 0
            # Reconstruct balances in the exported world frame, even on
            # requests with a nonzero commanded cruising velocity.
            impulse = z["integrals"]
            P = a["mass_kg"] * (z["velocity"] - z["velocity"][0]) - impulse[:, :3]
            H = z["H"] - z["H"][0] - impulse[:, 3:6]
            assert np.linalg.norm(P, axis=1).max() < 0.002
            assert np.linalg.norm(H, axis=1).max() < 0.002
            energy = z["energy"] - z["energy"][0]
            work = impulse[:, 6] + impulse[:, 8] + z["contact_work_J"] + z["bearing_work_J"]
            assert np.max(abs(energy - work)) <= 0.5
    return a, b


def test_unpowered_impact_and_controlled_recovery_records():
    rows = read("contacts/summary")
    assert len(rows) == 14 and {r["key"] for r in rows} == FIVE
    assert {r["id"] for r in rows if r["rated_speed_exceeded"]} == {"rx78_leg_28", "zaku_leg_28"}
    for row in rows:
        assert row["passed"] and row["normal_Ns"] > 0 and row["passive_normal_Ns"] > 0
        assert 0.019 < row["first_s"] < 0.021
        assert min(row["extra_parent_left_Ns"], row["extra_parent_right_Ns"]) > 0
        assert abs(row["half_normal_Ns"] / row["normal_Ns"] - 1) < 0.001
        assert abs(row["passive_half_normal_Ns"] / row["passive_normal_Ns"] - 1) < 0.001
        folder = "contacts/" + row["id"]
        a, _ = check_pair(folder + "/recovery")
        coast = read(folder + "/passive/impact")
        fine = read(folder + "/passive/refined")
        assert coast["input"] == read(folder + "/input") == fine["input"]
        for obs in coast, fine:
            assert obs["actuator_impulse_Ns"] == 0 and obs["contact_enabled"]
            assert obs["unobserved_replay_error"] <= 1e-9
            assert max(obs["P_error_Ns"], obs["H_error_Nms"]) < 0.002
            assert obs["energy_change_J"] < 0
            assert obs["transfer"]["max_direct_error"] < 1e-5
            assert obs["transfer"]["max_subtree_P_error_Ns"] < 0.002
            assert obs["transfer"]["max_subtree_H_error_Nms"] < 0.002
        with np.load(ROOT / folder / "passive/coast.npz") as z:
            count = len(coast["transfer"]["links"])
            assert z["parent_impulse"].shape == (len(z["t"]), count, 6)
            assert abs(z["direct_impulse"].sum(axis=1)).max() < 1e-6
            assert not np.any(z["contact_Ns"][:100])
            assert z["contact_Ns"][-1] == pytest.approx(row["passive_normal_Ns"])
            assert z["contact_work_J"][-1] == pytest.approx(row["passive_work_J"])
            assert np.max(abs(z["qvel"][:, 6:] - z["joint_no_contact"])) > 0.001
            with np.load(ROOT / folder / "recovery/flight.npz") as closed:
                for k in ("qpos", "qvel", "velocity", "com", "H"):
                    np.testing.assert_allclose(z[k][0], closed[k][0], rtol=0.0, atol=1e-8)
        assert a["contact"]["normal_Ns"] == pytest.approx(row["normal_Ns"])


def test_balanced_ambac_impact_and_energy_accounting():
    rows = read("contacts/ambac/summary")
    assert len(rows) == 14
    for row in rows:
        assert row["passed"] and row["fuel_kg"] == 0
        assert row["unbalanced_H_Nms"] > 100 and row["initial_H_Nms"] < 1e-5
        assert row["normal_Ns"] > 0
        folder = "contacts/ambac/" + row["id"]
        a, b = check_pair(folder)
        assert a["fuel_kg"] == b["fuel_kg"] == 0
        assert (
            read(folder + "/input")["state"]["joints"] == read(folder + "/unbalanced")["state"]["joints"]
        )
        assert row["initial_energy_kJ"] + row["work_kJ"] == pytest.approx(
            row["motor_absorbed_kJ"] + row["contact_loss_kJ"], abs=0.0005
        )


def test_restart_preserves_the_remaining_impulse():
    rows = read("contacts/restart/summary")
    assert len(rows) == 7
    for row in rows:
        assert row["passed"] and row["depth_m"] > 0.001
        assert row["remaining_normal_Ns"] > 0 and row["remaining_impulse_error_Ns"] < 1e-4
        assert max(row["saved_pose_error"], row["saved_rate_error"]) < 1e-7
        check_pair("contacts/restart/" + row["id"])


def test_contact_law_sensitivity_and_refinement():
    rows = read("contacts/sensitivity")
    assert len(rows) == 63
    assert len({(r["key"], r["part"], r["time_constant_s"], r["friction"]) for r in rows}) == 63
    for row in rows:
        assert row["passed"] and row["half_passed"]
        assert row["normal_Ns"] > 0 and row["dissipated_J"] > 0
        assert row["half_step_s"] == row["step_s"] * 0.5
        assert row["impulse_difference_pct"] < 0.2
        assert max(row["P_error_Ns"], row["H_error_Nms"]) < 0.002


def test_dynamic_fault_records_and_latch_comparison():
    rows = read("events/summary")
    assert len(rows) == 22 and all(r["passed"] for r in rows)
    assert sum(r["rated_speed_exceeded"] for r in rows) == 4
    for row in rows:
        folder = "events/" + row["id"]
        a, _ = check_pair(folder)
        e = read(folder + "/event")
        assert e["before_kg"] == pytest.approx(e["after_kg"] + e["detached_kg"])
        assert (
            max(e[k] for k in ("P_error_Ns", "H_error_Nms", "energy_error_J", "constraint_error"))
            <= 1e-4
        )
        assert a["mass_kg"] == pytest.approx(e["after_kg"])
        assert (e["detached_kg"] > 0) == (row["mode"] in ("both", "lost", "leg"))
        assert bool(e["latched_joints"]) == (row["mode"] == "locked")
    pure = read("latch/summary")
    assert len(pure) == 5 and {x["key"] for x in pure} == FIVE
    for row in pure:
        assert row["passed"] and row["fuel_kg"] == 0 and row["powered_fuel_kg"] > 0
        assert row["initial_H_Nms"] < 0.002 and row["spin_deg_s"] > 0.1
        key = row["key"]
        with (
            np.load(ROOT / "latch" / key / "flight.npz") as a,
            np.load(ROOT / "events" / (key + "_locked") / "flight.npz") as b,
        ):
            assert not a["u"].any()
            for k in ("qpos", "qvel", "H", "velocity", "com"):
                np.testing.assert_allclose(a[k][0], b[k][0], atol=1e-7)


def test_standard_random_and_failure_feedback_records():
    standard, probe = read("feedback/standard"), read("feedback/probe")
    assert Counter(r["group"] for r in standard) == dict(matched=17, moving=10, drift=10, failure=10)
    assert len(probe) == 100 and sum(bool(x["valve"]) for x in probe) == 50
    assert len({r["id"] for r in standard + probe}) == 147
    for rows in standard, probe:
        assert any(r["normal_Ns"] > 0 for r in rows)
        for row in rows:
            assert row["passed"] and row["self_contact"] == "allow"
            a, b = check_pair("feedback/" + row["id"], saved=rows is standard)
            assert a["contact"]["count"] == row["episodes"]
            assert b["contact"]["count"] == row["half_episodes"]
            assert row["delta_fuel_kg"] < 0.02
            assert row["delta_joint_deg"] < 0.1 and row["delta_com_m"] < 0.001
    t = read("feedback/timing")
    assert t["calls"] == t["repetitions"] * sum(x["ticks"] for x in standard if x["group"] == "matched")
    assert t["percentiles_ms"]["95"] >= t["percentiles_ms"]["50"] > 0


def test_epoch_and_powered_planner_examples():
    rows = read("planner/summary")
    assert len(rows) == 16
    assert len(list((ROOT / "planner/templates").glob("*.json"))) == 18
    for row in rows:
        assert row["verified_trials"] and max(row["error_deg"], row["half_error_deg"]) <= 0.001
        if row["case"].startswith("mid_"):
            assert row["capture_s"] > 0 and row["fuel_kg"] == 0
    with (
        np.load(ROOT / "planner/rx78_cruise/flight.npz") as a,
        np.load(ROOT / "planner/rx78_continue/flight.npz") as b,
    ):
        for k in ("qpos", "qvel", "velocity", "com", "H"):
            np.testing.assert_allclose(a[k][-1], b[k][0], atol=1e-6)


def test_post_recovery_reachability_and_fault_envelope():
    stats = read("summary")
    assert len(stats["rows"]) == len(stats["refined"]) == 34
    for family in ("rows", "refined"):
        assert all(r["passed"] and r["drift_s"] == pytest.approx(2.0, abs=1e-10) for r in stats[family])
    for prefix, count in (("next/", 267), ("next/rcs/", 442)):
        rows = read(prefix + "rows")
        assert len(rows) == 17 * 26 and sum(r["passed"] for r in rows) == count
        assert sum(r["verified"] for r in read(prefix + "summary")) == count
        for row in rows:
            if row["passed"]:
                assert max(row["error_deg"], row["half_error_deg"]) < 0.001
                assert (row["fuel_kg"] == 0) == (prefix == "next/")
    envelope = read("envelope/summary")
    assert len(envelope) == 17
    with np.load(ROOT / "envelope/sphere.npz") as grid:
        assert grid["directions"].shape == (2562, 3) and grid["faces"].shape == (5120, 3)
        assert np.allclose(np.linalg.norm(grid["directions"], axis=1), 1)
    for e in envelope:
        base = "envelope/solutions/" + e["key"] + "_" + e["case"]
        assert len(read(base + "_angular")["rays"]) == 26
        with np.load(ROOT / (base + ".npz")) as z:
            g = z["accelerations"]
            assert g.shape == (2562,) and np.all(g > 0)
            assert e["guaranteed_m_s2"] <= min(g) + 1e-6
        assert e["max_burn_error_m_s"] < 1e-5 and e["max_burn_rotation_deg"] < 0.001


def test_independent_follow_on_branches_and_assisted_strokes():
    for folder, total, good in (("follow_on", 312, 312), ("assisted", 108, 81)):
        rows = read("../" + folder + "/rows")
        assert len(rows) == total and sum(r["passed"] for r in rows) == good
        assert len({r["id"] for r in rows}) == total
        for row in rows:
            if not row["passed"]:
                assert row["reason"]
                continue
            for run in row, row["refined"]:
                assert run["drift_s"] == pytest.approx(2.0, abs=1e-10)
                assert max(run["hold_error_deg"], run["hold_rate_deg_s"], run["joint_drift_deg"]) < 0.001


def test_response_ledger_and_passive_no_motor_baseline():
    data = read("feedback/response")
    assert len(data) == 147 and all(r["passed"] for r in data)
    assert sum(r["brief_episodes"] for r in data) == 604
    assert sum(r["separate_episodes"] for r in data) == 98
    assert sum(r["separate_normal_Ns"] for r in data) < 0.25 * sum(r["brief_normal_Ns"] for r in data)
    summary = read("passive/summary") + read("passive/momentum/summary")
    assert len(summary) == 32
    assert all(x["max_motor_Nm"] == 0 and x["half_max_motor_Nm"] == 0 for x in summary)
    assert Counter(x["mode"] for x in summary if x["passed"] and x["half_passed"]) == dict(
        free=2, damped=8, coast=4, momentum=7
    )
