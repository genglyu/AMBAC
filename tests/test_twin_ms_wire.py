"""Mechanical checks for the wired experiment, its latch and its counterexamples."""

# ruff: noqa: E402
import json

import mujoco as mj
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.condition import assemble
from ambac.twin.controller import Request
from ambac.twin.flight import flight
from ambac.twin.ms_authority import DEST, FLIGHT
from ambac.twin.ms_guard import FOLDER, plan, setup
from ambac.twin.ms_latch import latch
from ambac.twin.ms_reel import Experiment, line_force
from ambac.twin.ms_tether import OUT, Coupled, stats
from ambac.twin.ms_trade import grade
from ambac.twin.ms_vector import MainDrive, validate
from ambac.twin.ms_wire_study import CONTINUE, STUDY


def read(p):
    return json.loads(p.read_text())


def test_line_passive_unilateral_law_and_energy():
    k = 200000.0
    for x in [-0.001, 0.0, 0.0001, 0.002, 0.01]:
        for v in [-2.0, -0.05, 0.0, 0.05, 2.0]:
            t, dissipated = line_force(x, v, k, 6500.0)
            assert t >= 0.0 and dissipated >= 0.0
            assert t * v == pytest.approx(k * max(x, 0.0) * v + dissipated)
            if x <= 0.0:
                assert t == 0.0
    assert line_force(0.01, -2.0, k, 6500.0)[0] == 0.0
    assert line_force(0.001, 0.1, k, 6500.0)[0] == pytest.approx(200.0 + 325.0)


@pytest.mark.parametrize(
    "spec",
    [
        dict(pose=[0.0, 3.0]),
        dict(kick=-1.0),
        dict(drum_kg=0.0),
        dict(damping=-1.0),
        dict(anchor_depth=0.38),
        dict(wire_radius=0.039, anchor_depth=0.36),
        dict(reel_speed=np.nan),
        dict(spread=32.0, gimbal=24.0),
        dict(tension_limit=1500.0),
        dict(mother="free"),
        dict(centering=1.01),
        dict(disabled="front_l"),
        dict(collar="yes"),
    ],
)
def test_reject_inconsistent_hardware(spec):
    with pytest.raises(ValueError):
        Experiment(**spec)


def test_model_rejects_interpenetration_and_bad_clocks():
    for dt in (0.0, -0.01, 0.011, np.nan):
        with pytest.raises(ValueError):
            Coupled(dt=dt)
    with pytest.raises(ArithmeticError, match="Contact"):
        Coupled(Experiment(pose=(0.0, 0.0, 0.0)))


@pytest.mark.parametrize("sides", ["l", "lr"])
def test_independent_reel_dofs_dark_departure_and_internal_work(sides):
    sim = Coupled(Experiment(sides=sides))
    assert sim.before_clearance > 0.10
    assert sim.m.nv == 6 + 7 * len(sides)
    assert sim.change["removed_kg"] == pytest.approx(11019.888 * len(sides))
    assert sim.change["P_error_Ns"] < 1.0e-7 and sim.change["H_error_Nms"] < 1.0e-6
    assert sim.change["separation_work_J"] > 0.0
    previous = mj.get_mjcb_control()
    z = sim.run(until=0.4)
    assert mj.get_mjcb_control() is previous
    report = stats(sim, z)
    assert report["peak_energy_error_J"] < 0.002
    assert report["peak_P_error_Ns"] < 1.0e-6
    assert report["peak_H_error_Nms"] < 1.0e-5
    for side in sides:
        assert not z["forces_" + side].any()
        assert (z["tension_" + side] >= 0.0).all()
        assert z["line_" + side][-1] > 0.65
        assert z["axial_" + side][-1] > 0.5
        assert not z["caught_" + side].any()
    with pytest.raises(ValueError, match="capture"):
        latch(sim, z)
    with pytest.raises(ValueError, match="fresh"):
        sim.run(until=0.2)


def test_conservation_and_real_lock_after_a_complete_round_trip():
    z = np.load(OUT / "dual/flight.npz")
    result = read(OUT / "dual/result.json")
    assert result["strict_pass"] and not result["skin"]["hits"]
    assert result["peak_P_error_Ns"] < 1.0e-7 and result["peak_H_error_Nms"] < 0.00001
    assert result["peak_energy_error_J"] < 0.01
    assert result["loads"]["max_unreduced_residual_Nm"] < 1.0e-6
    assert result["duration_s"] == pytest.approx(56.4)
    assert result["max_mother_deg"] < 0.17 and result["max_displacement_m"] < 0.02
    for s in "lr":
        hand = result["hands"][s]
        assert hand["station_error_m"] < 0.001
        assert hand["arrival"]["radial_m"] < 0.009
        assert hand["peak_tension_N"] < 9100.0
        assert hand["peak_rate_bound_deg_s"] <= 45.000001
        assert np.all(np.diff(z["caught_" + s].astype(int)) >= 0)
        assert z["t"][np.argmax(z["caught_" + s])] == pytest.approx(hand["capture_s"])
        assert hand["capture_s"] < z["t"][-1] - 6.0
        assert not z["forces_" + s][z["t"] >= 31.0].any()
        assert z["axial_" + s][-1] < 5.0e-6
    for case in CONTINUE:
        for which in ("result", "refined"):
            d = read(OUT / case / (which + ".json"))
            lock = d["lock"]
            assert lock["mass_kg"] == pytest.approx(231900.0)
            assert lock["projection_m"] < 3.0e-5
            assert lock["coast_s"] == pytest.approx(2.0)
            assert max(lock[k] for k in lock if "_error_" in k) < 1.0e-7
            assert lock["post_coast_speed_m_s"] < 1.0e-5 and lock["post_coast_omega_deg_s"] < 0.001
            req = Request.parse(lock["after_unlock"])
            assert len(req.craft.q) == 6
            assert not d["continuation"]["skin"]["hits"]
            assert d["continuation"]["target_error_deg"] < 0.001


def test_off_course_or_unsafe_return_is_not_reported_as_latched():
    table = {r["id"]: r for r in read(OUT / "summary.json")}
    assert table.keys() == STUDY.keys()
    assert sum(r["strict_pass"] for r in table.values()) == 17
    for key, row in table.items():
        assert row["half_pass"] == row["strict_pass"]
        assert row["strict_pass"] == row["brief_pass"] == (OUT / key / "coast.npz").exists()
    for key in ("parallel", "unrestricted", "moderate", "small", "shallow", "uncentred"):
        assert table[key]["status"] == "ready"
        assert table[key]["first_hit_s"] is not None and not table[key]["strict_pass"]
    assert table["pd"]["manoeuvre_peak_deg"] > 100 * table["left"]["manoeuvre_peak_deg"]
    assert table["off"]["max_mother_deg"] > 20.0
    assert not table["no_guide"]["route_ok"]


def test_dominated_candidates_and_rejected_shortcuts_are_excluded():
    rows = [
        dict(id=k, total_fuel_kg=m, duration_s=t, positive_drive_J=e, accepted=ok)
        for k, m, t, e, ok in [
            ("a", 200, 55, 1.7e5, True),
            ("b", 300, 58, 2.0e5, True),
            ("c", 230, 42, 2.1e5, True),
            ("d", 40, 5, 1.0e4, False),
        ]
    ]
    best = grade(rows, dict(time=(0, 1, 0), fuel=(1, 0, 0)))
    assert best == {"time": "c", "fuel": "a"}
    assert [r["id"] for r in rows if r["pareto"]] == ["a", "c"]
    assert rows[-1]["time"] is None
    with pytest.raises(ValueError):
        grade(rows, dict(invalid=(0, 0, 0)))


def test_counterstroke_controls_euler_free_base_without_external_impulse(tmp_path):
    p, r = setup(tmp_path)
    model = plan(p, r, "ambac")
    z, s = flight(r, model, 4.0, settle=0.4, passive=True)
    assert not z["u"].any()
    assert s["hold_pass"] and s["path_error_deg"] < 0.0001
    assert s["work_kJ"] == pytest.approx(343.26, rel=1.0e-4)
    q = z["qpos"][:, 7:]
    assert all(np.ptp(q[:, k]) > 0.03 for k in [3, 4, 5, 8, 9, 15])
    ref = read(FOLDER / "results.json")
    assert ref["direct"]["raw_first_s"]["hull"] < 1.9
    assert ref["ambac"]["on_target"] and ref["ambac"]["minimum_shield_gap_m"] > 0.19
    assert ref["ambac"]["initial_direction_cover"] > 0.96
    assert ref["isolated"]["actual_end_angle_deg"] > 21.0
    assert not ref["fast_rcs"]["on_target"] and ref["rcs"]["on_target"]
    errors = [d["peak_deg"] for d in ref["convergence"]]
    assert len(errors) == 4 and np.all(np.array(errors[1:]) < np.array(errors[:-1]) / 10)
    for row in ref["sensitivity"]:
        assert row["on_target"] == (row["plan"] == "updated")


@pytest.mark.parametrize("key", sorted(FLIGHT))
def test_replay_saved_fixed_shape_directional_witnesses(key):
    suffix, vector, _ = FLIGHT[key]
    c = assemble(key + suffix, physical=True)
    r = c.vehicle("native")
    a = np.load(DEST / (key + "_swing.npz"))
    grid = np.load(DEST / "grid.npz")
    if vector == "main":
        drive = MainDrive(r, validate(c, {}))
        np.testing.assert_array_equal(drive.ids, a["ids"])
    assert len(a["a"]) == len(grid["weight"]) == 2562 and a["names"].tolist() == r.names
    assert np.max(a["u"][~a["permitted"]], initial=0.0) < 1.0e-6
    for i in (0, 123, 1805, np.argmax(a["a"]), np.argmin(a["a"])):
        if vector == "main":
            r.steering_axes = a["axes"][i]
            np.testing.assert_allclose(a["sites"][i], drive.sites(r.steering_axes), atol=1.0e-8)
        r.at(a["q"])
        r.fire(r.d, a["u"][i])
        r.d.ctrl[:] = a["tau"][i]
        mj.mj_forward(r.m, r.d)
        np.testing.assert_allclose(r.d.qacc[:3], grid["direction"][i] * a["a"][i], atol=1.0e-7)
        np.testing.assert_allclose(r.d.qacc[3:], 0.0, atol=1.0e-7)


def test_trade_front_matches_accepted_two_clock_costs():
    selection = read(OUT / "trade/selection.json")
    rows = read(OUT / "trade/summary.json")
    assert selection["count"] == len(rows) == 36
    assert selection["accepted"] == sum(r["accepted"] for r in rows) == 22
    assert grade(rows) == selection["best"] == selection["half_best"]
    assert selection["pareto"] == [r["id"] for r in rows if r["pareto"]]
    for ref in selection["pareto"]:
        d = read(OUT / "trade" / ref / "result.json")
        assert d["route_ok"] and d["strict_pass"] and d["half"]["strict_pass"]
        assert (OUT / "trade" / ref / "flight.npz").is_file()
        assert d["config"]["sides"] == "lr" and d["config"]["distance"] == 24.0
        assert d["config"]["offset"] == 1.0 and d["config"]["dwell"] == 1.6


def test_recovery_clearance_uses_both_hands_and_both_integration_steps():
    from ambac.twin.ms_margin import SCENARIOS, job

    home = OUT / "trade"
    frontier = {r["id"]: r for r in read(home / "summary.json") if r["pareto"]}
    cases = read(home / "sensitivity/summary.json")
    assert len(cases) == len(frontier) * len(SCENARIOS) == 48
    assert {(r["id"], r["case"]) for r in cases} == {
        (ref, label) for ref in frontier for label in SCENARIOS
    }
    clearance = {ref: 45.0 - r["gate_error_mm"] for ref, r in frontier.items()}
    for record in cases:
        ref, label = record["id"], record["case"]
        experiment = job(ref, label)
        entry_mm = []
        for step in ("result", "refined"):
            d = read(home / "sensitivity" / ref / label / (step + ".json"))
            assert d["strict_pass"] and d["lock"]["post_coast_speed_m_s"] < 1e-5
            assert d["config"] == json.loads(json.dumps(vars(experiment)))
            entry_mm.extend(d["hands"][s]["arrival"]["radial_m"] * 1000 for s in "lr")
        assert record["accepted"] and record["peak_entry_mm"] == pytest.approx(max(entry_mm))
        clearance[ref] = min(clearance[ref], 45.0 - max(entry_mm))

    def best(limit):
        valid = [k for k, gap in clearance.items() if gap >= limit]
        return min(valid, key=lambda k: frontier[k]["balanced"], default=None)

    assert best(0) == "brisk_mid_1700" and clearance[best(0)] == pytest.approx(2.296, abs=0.001)
    assert best(10) == "cruise_far_1700" and clearance[best(10)] == pytest.approx(29.046, abs=0.001)
    assert best(30) == "cruise_mid_1700"
    assert best(45) is None


def test_latched_valve_failures_of_actually_loaded_jets_persist():
    from ambac.twin.ms_wire_study import FAULTS

    for name, params in FAULTS.items():
        disabled = params["disabled"]
        source = "dual" if params.get("sides", "lr") == "lr" else "left"
        original = read(OUT / source / "result.json")
        assert all(original["per_valve_Ns"][j] > 100.0 for j in disabled)
        for tag in ("result", "refined"):
            d = read(OUT / "faults" / name / (tag + ".json"))
            assert d["strict_pass"] and d["continuation"]["skin"]["exposure"]["clear"]
            assert d["total_fuel_kg"] > original["total_fuel_kg"]
            state = d["lock"]["after_unlock"]["state"]
            assert all(d["per_valve_Ns"][j] == 0.0 and state["ports"][j] == 0.0 for j in disabled)
        flight = OUT / "faults" / name / "next"
        names = read(flight / "feedback.json")["port_names"]
        assert not np.load(flight / "flight.npz")["u"][:, [names.index(j) for j in disabled]].any()
