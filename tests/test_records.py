"""Check the downloadable logs independently of the planner's acceptance path."""

import csv
import json
from pathlib import Path

import numpy as np
import pytest

from ambac.dynamics import G0, ISP
from ambac.flight import fly
from ambac.mission import Mission, Options, Weights
from ambac.spatial import model, rotation
from ambac.spatial_export import orientation
from ambac.verify_spatial import from_record

RESULTS = Path(__file__).resolve().parents[1] / "results"
S = RESULTS / "spatial"


def records(path):
    with path.open(encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def test_full_orientation_coverage():
    cases = records(S / "coverage.csv")
    assert len(cases) >= 256
    pairs = {}
    for data in cases:
        assert data["valid"] == "True" and not data["reason"]
        for key in (
            "hold_error_deg",
            "hold_joint_drift_deg",
            "hold_omega_deg_s",
            "final_joint_rate_deg_s",
            "joint_closure_deg",
            "attitude_error_deg",
        ):
            assert 0 <= float(data[key]) < 0.001
        assert float(data["min_clearance_m"]) > 0
        assert float(data["max_com_drift_m"]) < 1.0e-4
        if data["mode"] == "ambac":
            assert float(data["propellant_kg"]) == 0
        poses = tuple(float(data[f"{name}_{axis}"]) for name in ("start", "goal") for axis in "wxyz")
        pairs.setdefault(poses, set()).add(data["mode"])
    assert len(pairs) >= 128
    assert all(modes == {"ambac", "hybrid"} for modes in pairs.values())


def test_summary_matches_state_logs():
    plans = json.loads((S / "plans.json").read_text())
    summaries = {r["name"]: r for r in records(S / "summary.csv")}
    checks = {r["name"]: r for r in records(S / "clearance.csv")}
    assert len(plans) == len(checks) == len(summaries)
    for record in plans:
        p = from_record(record)
        s = summaries[p.name]
        assert float(checks[p.name]["reference_lower_bound_m"]) > 0
        assert float(checks[p.name]["full_m"]) > 0
        with np.load(S / "traces" / (p.name + ".npz")) as a:
            q, v, hold, integral = [a[k] for k in ("qpos", "qvel", "hold", "integral")]
            assert len(q) == int(checks[p.name]["points"])
            assert a["t"][-1] == pytest.approx(p.duration)
            np.testing.assert_array_equal(np.r_[q[-1], v[-1]], hold[0, 1:])
            assert hold[-1, 0] == pytest.approx(float(s["hold_s"]))
            error = (rotation(p.goal).inv() * rotation(hold[:, 4:8])).magnitude()
            assert np.rad2deg(error.max()) == pytest.approx(float(s["hold_error_deg"]), abs=1e-11)
            assert np.rad2deg(error.max()) < 0.001
            assert np.rad2deg(np.abs(hold[:, 23:]).max()) < 0.001
            if p.closed:
                assert np.rad2deg(np.abs(hold[:, 8:20]).max()) < 0.001
            assert np.all(np.diff(integral[:, 6]) >= 0)
            assert np.all(np.diff(integral[:, 9]) >= 0)
            assert integral[-1, 6] / (G0 * ISP) == pytest.approx(float(s["propellant_kg"]))
            assert integral[-1, 9] == pytest.approx(float(s["positive_work_J"]))
            assert np.abs(a["jet_force"].reshape(-1, 4, 3).sum(axis=1)).max() < 1.0e-7
            h = a["H"]
            e = a["kinetic"]
            assert np.linalg.norm(h - h[0] - integral[:, 3:6], axis=1).max() == pytest.approx(
                float(s["H_error_Nms"])
            )
            assert np.abs(e - e[0] - integral[:, 7] - integral[:, 8]).max() == pytest.approx(
                float(s["energy_error_J"])
            )
            w = Weights(**record["options"]["weights"])
            assert w.loss(float(s["propellant_kg"]), integral[-1, 9], p.duration) == pytest.approx(
                float(s["loss"])
            )


def test_route_no_state_reset():
    folder = RESULTS / "route"
    last = None
    t = 0
    for segment in records(folder / "summary.csv"):
        with np.load(folder / "traces" / ("waypoint" + segment["leg"] + ".npz")) as a:
            if last is not None:
                np.testing.assert_array_equal(last, np.r_[a["qpos"][0], a["qvel"][0]])
            assert float(segment["start_s"]) == pytest.approx(t)
            t += a["t"][-1] + a["hold"][-1, 0]
            assert float(segment["end_of_hold_s"]) == pytest.approx(t)
            assert float(segment["hold_error_deg"]) < 0.001
            last = a["hold"][-1, 1:]


def test_fixed_axes_cost_and_real_torque():
    target = orientation([11, -9, 27])
    task = Mission(target, options=Options(mode="hybrid", fixed_axes=True))
    r = task.run(steps=1000)
    s = r.stats
    assert s["fixed_axes"] and s["peak_gimbal_deg"] == 0
    assert s["predicted_loss"] == pytest.approx(s["loss"], rel=0.0003)
    gimbal = fly(r.plan, steps=1000)
    assert gimbal.stats["propellant_kg"] < s["propellant_kg"]
    np.testing.assert_allclose(r.data["qpos"], gimbal.data["qpos"], atol=1e-10)
    m = model()
    ids = [m.site_bodyid[m.site(k).id] - 1 for k in ("wrist_l", "wrist_r", "ankle_l", "ankle_r")]
    q = r.data["body_quat"][:, ids].reshape(-1, 4)
    force = r.data["jet_force"].reshape(-1, 3)
    demand = np.abs(rotation(q).inv().apply(force)).sum(axis=1)
    assert demand.max() <= s["peak_jet_N"] + 1e-6 <= 1000.00001
    assert demand.max() == pytest.approx(s["fixed_axes_demand_N"], rel=0.01)


def test_payload_feedback_and_self_spin():
    summary = records(RESULTS / "feedback" / "summary.csv")
    assert len(summary) == 60
    for s in summary:
        assert s["reached"] == "True"
        assert float(s["final_error_deg"]) < 0.001
        assert float(s["final_omega_deg_s"]) < 0.001
        if s["correction"] == "ambac":
            assert float(s["extra_propellant_kg"]) == 0
    for method in ("ambac", "jets"):
        rows = [
            r for r in records(RESULTS / "feedback" / "steps.csv") if r["task"] == "p10_dry_" + method
        ]
        assert float(rows[0]["hold_error_deg"]) > 0.25
        assert float(rows[-1]["hold_error_deg"]) < 0.001
        assert float(rows[-1]["arrival_s"]) == pytest.approx(
            sum(float(r["duration_s"]) for r in rows) + 2 * (len(rows) - 1)
        )
    off, on = records(S / "spin.csv")
    assert float(off["initial_H_Nms"]) == pytest.approx(float(off["final_H_Nms"]), rel=1e-6)
    assert float(off["final_omega_deg_s"]) > 3.0
    assert float(on["final_H_Nms"]) < 0.001
    assert float(on["hold_error_deg"]) < 0.001


@pytest.mark.parametrize("file", ["quarter_turn.csv", "refine_36.csv"])
def test_signed_quarter_turns(file):
    axes = {}
    for r in records(RESULTS / "directions" / file):
        assert r["valid"] == "True"
        axis = tuple(float(r["axis_" + i]) for i in "xyz")
        q = [float(r["goal_" + k]) for k in "wxyz"]
        np.testing.assert_allclose(rotation(q).as_rotvec(degrees=True), 90 * np.asarray(axis), atol=1e-8)
        assert float(r["hold_error_deg"]) < 1e-3
        assert float(r["hold_omega_deg_s"]) < 1e-3
        assert float(r["final_joint_rate_deg_s"]) < 1e-3
        assert float(r["min_clearance_m"]) > 0
        axes.setdefault(axis, set()).add(r["mode"])
    assert len(axes) == 266
    assert all(group == {"ambac", "hybrid", "jets"} for group in axes.values())


def test_diversion_matches_original_then_stops_at_new_goal():
    from ambac.divert import Diversion, Redirect
    from ambac.verify_spatial import get_records

    out = RESULTS / "divert"
    details = json.loads((out / "switch.json").read_text())
    k = details["switch_step"]
    task = Diversion(
        get_records()[details["original"]["name"]],
        rotation(details["new_goal"]),
        k / details["source_steps"],
        Weights(**details["weights"]),
    )
    rerun = task.verify(Redirect(**details["pulse"]))
    assert rerun.stats["switch_body_rate_deg_s"] > 1
    assert rerun.stats["switch_joint_rate_deg_s"] > 5
    assert rerun.stats["hold_error_deg"] < 1e-3
    with np.load(out / "trace.npz") as a:
        np.testing.assert_allclose(a["qpos"], rerun.data["qpos"], atol=1e-8)
        np.testing.assert_allclose(a["qvel"], rerun.data["qvel"], atol=1e-8)
        for key, initial in [("qpos", task.initial), ("qvel", task.velocity)]:
            np.testing.assert_allclose(a[key][: k + 1], initial, atol=1e-10)
        assert np.rad2deg(np.abs(a["qpos"][k, 9::3])).min() > 0.2
