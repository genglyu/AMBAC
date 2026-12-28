"""Free-body, actuator, allocation and continuous-direction checks for shoulder jets."""

import csv
import json

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from ambac.dynamics import G0, ISP, motor_effort
from ambac.mission import Weights
from ambac.omni import check_levels, measured, move, playback, pulse, schedule, web
from ambac.omni_feedback import guided, priority
from ambac.omni_map import GUARD, MOUNT, STANCES, check_ball, make, radial, read_map, stance
from ambac.omni_study import FAILED, cases, diameter
from ambac.omni_sweep import unfold
from ambac.omni_valves import pulsed
from ambac.soles import HOME
from ambac.spatial import Connection
from ambac.stance import copy_elbow
from ambac.verniers import OUT, Supply, unit


def test_actual_side_port_and_elbow_window():
    rig, supply = make("arm")
    g = rig.geometry(HOME, extra=GUARD)
    assert rig.mass == pytest.approx(60000.0)
    assert g.clear[-2:].tolist() == [False, True]
    assert g.force[1, -2] < -0.9 and g.force[1, -1] > 0.9
    geom = np.zeros(1, np.int32)
    depth = mj.mj_ray(rig.m, rig.d, g.positions[-2], -g.force[:, -2], None, 1, -1, geom)
    assert depth == pytest.approx(0.38) and rig.m.geom(geom[0]).name == "shield"
    with pytest.raises(ValueError):
        check_levels(g, supply, np.eye(26)[-2])
    for deg, extra in ((5.0, 0.0), (5.0, GUARD), (7.0, 0.025)):
        angle = np.deg2rad(deg)
        lo = np.rad2deg(np.arcsin((2.025 + 0.78 * np.tan(angle) + extra / np.cos(angle)) / 2.5))
        for a, expected in (
            (lo - 0.01, False),
            (lo + 0.01, True),
            (180 - lo - 0.01, True),
            (180 - lo + 0.01, False),
        ):
            assert bool(rig.geometry(copy_elbow(a), extra=extra, degrees=deg).clear[-2]) == expected


def test_mount_orientation_and_disabled_valve():
    for k in MOUNT:
        rig, supply = make(k)
        g0 = rig.geometry()
        q, _ = stance(rig, "rapid")
        g = rig.geometry(q, extra=GUARD)
        if k == "collar":
            np.testing.assert_allclose(g.force[:, -2:], g0.force[:, -2:])
            np.testing.assert_allclose(g.positions[-2:], g0.positions[-2:])
        else:
            assert np.linalg.norm(g.force[:, -2:] - g0.force[:, -2:]) > 0.1
        f, u = g.allocator(supply).radial([0, -1, 0])
        assert (f > 1.6) == (k in ("arm", "no_right"))
        if k == "off":
            assert not np.any(u[-2:])


def test_actuator_load_and_trim_from_independent_mu_jacobians():
    rig, supply = make("arm")
    q, _ = stance(rig, "standby")
    g = rig.geometry(q, extra=GUARD)
    m = rig.m
    d = mj.MjData(m)
    d.qpos[7:] = q
    mj.mj_forward(m, d)
    w = np.array([0.33, -0.44, 0.56, 1.11, -0.22, 0.73])
    u = g.allocator(supply).solve(w)
    check_levels(g, supply, u)
    rig.bank.apply(m, d, u)
    jac = np.zeros((3, m.nv))
    expected = np.zeros(m.nv)
    for j in np.flatnonzero(u):
        mj.mj_jacSite(m, d, jac, None, rig.bank.sites[j])
        expected += jac.T @ rig.bank.forces[j]
    np.testing.assert_allclose(d.qfrc_applied, expected, atol=1.0e-10)
    np.testing.assert_allclose(
        g.holding @ u, motor_effort(m, d, np.zeros(m.nu), rig.inertia) / 1000, atol=1.0e-10
    )
    np.testing.assert_allclose(np.r_[g.force @ u, g.moment @ u], w, atol=1.0e-9)
    with pytest.raises(ValueError):
        check_levels(g, Supply(total=0.01), u)
    with pytest.raises(ValueError):
        check_levels(g, supply, -u)


def test_joint_countermotion_holds_trunk_on_entire_curve():
    rig, _ = make("arm")
    q, prep = stance(rig, "rapid")
    pose, rate, acc = prep.trajectory(186, 0.85)
    np.testing.assert_allclose(pose[0], HOME)
    np.testing.assert_allclose(pose[-1], q)
    np.testing.assert_allclose([acc[0], acc[-1], rate[0], rate[-1]], 0.0, atol=1.0e-9)
    B = Connection(rig.m).matrices(pose)[:, :, 3:]
    assert np.max(abs(B @ rate[..., None])) < 1.0e-8
    assert np.ptp(pose[:, 3]) > 0.4 and np.ptp(pose[:, 17]) > 0.01 and rig.reserve(q) > 0.15


@pytest.mark.parametrize("kind", MOUNT)
def test_ball_primal_dual_and_polar_time_witnesses(kind):
    rig, s = make(kind)
    for name in STANCES:
        row = read_map(name, kind)
        lp = rig.geometry(np.array(row["q"]), extra=GUARD).allocator(s)
        for angular in (False, True):
            ball = row["moment_ball" if angular else "force_ball"]
            check_ball(lp, ball, angular)
            n = np.array(ball["direction"])
            planes = np.array(row["moment_planes" if angular else "force_planes"])
            val = lp.radial(n, angular)[0]
            assert ball["lower"] - 2.0e-7 <= val <= ball["upper"] + 2.0e-7
            assert val == pytest.approx(radial(planes, n), abs=2.0e-7)
        upper, n = diameter(row["force_planes"])
        assert 1 / lp.radial(n)[0] + 1 / lp.radial(-n)[0] == pytest.approx(upper, abs=1.0e-6)


def test_roll_and_cross_track_impulse_disappear_with_compensation():
    raw, trim = (pulse(t).stats for t in [False, True])
    assert not raw["arrived"] and trim["arrived"]
    assert raw["moment_body_kNm"][0] < -3.0 and raw["hold_error_deg"] > 0.35
    assert raw["force_body_kN"][1] == pytest.approx(trim["force_body_kN"][1])
    assert trim["hold_velocity_m_s"] < 1.0e-8 and trim["hold_error_deg"] < 1.0e-7
    assert raw["fuel_kg"] == pytest.approx(1000 / (ISP * G0))
    assert raw["fuel_kg"] < trim["fuel_kg"]


def test_analytical_burn_schedule_and_turn_overlap():
    ax = ((2.0, np.array([2.0, 1.0])),)
    rev = ((1.0, np.array([0.5, 0.5])),)
    base = schedule(0.20, 60000.0, ax, rev)
    assert base.duration == pytest.approx(6.0)
    assert base.push_s == pytest.approx(2.0)
    assert base.brake_s == pytest.approx(4.0)
    assert base.fuel_kg == pytest.approx(10000 / (ISP * G0))
    fast = schedule(0.20, 60000.0, ax, rev, mandatory_coast=5.0)
    slow = schedule(0.20, 60000.0, ax, rev, mandatory_coast=5.0, turn_work=7.0e6, weights=Weights())
    assert slow.coast_s > fast.coast_s and slow.fuel_kg < fast.fuel_kg
    for v in slow.speed * np.array([0.99, 1.01]):
        coast = 0.2 / v - 45 * v
        assert (
            Weights().loss(v / slow.speed * slow.fuel_kg, 7.0e6 / coast**2, coast + 90 * v) > slow.cost
        )


def test_arbitrary_initial_attitude_and_six_dof_hold():
    start = Rotation.from_euler("ZYX", [160, 87, -99], degrees=True)
    offset = [0.02, -0.1, 0.067]
    flight = move("standby", vector=offset, start=start)
    rec, data = measured(flight)
    assert rec["stats"]["arrived"] and rec["stats"]["peak_angle_deg"] < 1.0e-5
    np.testing.assert_allclose(data["com"][-1] - data["com"][0], offset, atol=1.0e-6)
    frames = np.array(playback(rec, data)["frames"])
    assert frames.shape[1] == 97 and np.diff(frames[:, 0]).min() > 0
    assert frames[-1, 29] == pytest.approx(rec["stats"]["fuel_kg"], abs=2.0e-6)
    assert not np.any(frames[-1, 63:95])
    np.testing.assert_allclose(frames[:, 92:95], 0.0, atol=1.0e-6)


def test_unfold_and_fire_while_plume_is_free():
    f = unfold("clear")
    assert f.stats["arrived"] and f.stats["unfold_speed"] > 0.0
    assert 0.0 < f.stats["shoulder_on_s"] < f.stats["prep_s"]
    assert f.stats["plume_lower_m"] >= GUARD
    assert f.stats["total_s"] < 5.5
    rig = f.rig
    d = f.runs[0].data
    for j in range(0, len(d["qpos"]), 5):
        g = rig.geometry(d["qpos"][j, 7:], extra=GUARD)
        levels = np.linalg.norm(d["jet_force"][j].reshape(-1, 3), axis=1) * 0.001
        check_levels(g, f.supply, levels)
    for a in f.sweep.log:
        assert all(clear or force == 0 for clear, force in zip(a["clear"], a["levels"], strict=True))


def test_preserve_moment_before_force():
    rig, s = make("arm")
    g = rig.geometry(extra=GUARD)
    lp = g.allocator(s)
    F = np.array([0.0, -4.0, 0.0])
    M = np.array([0.0, 0.0, 1.0])
    u, b, c = priority(lp, F, M)
    assert 0.0 < b < 0.5 and c == pytest.approx(1.0)
    np.testing.assert_allclose(g.force @ u, F * b, atol=1.0e-7)
    np.testing.assert_allclose(g.moment @ u, M, atol=1.0e-7)


def test_live_fault_reallocation_and_zeroed_commands():
    flight = guided(fault=True)
    log = flight.feedback
    j = next(i for i, r in enumerate(log) if r["failed"])
    assert log[j]["lost_kN"] > 0.7 and not log[j]["detected"] and log[j + 1]["detected"]
    assert all(not x["levels"][-2] for x in log[j:])
    assert flight.stats["arrived"] and flight.stats["error_mm"] < 0.1


def test_switched_valves_instantaneous_supply():
    flight = pulsed(10.0, fault=True)
    a = flight.runs[0].data
    F = np.linalg.norm(a["jet_force"].reshape(len(a["t"]), -1, 3), axis=2) * 0.001
    np.testing.assert_allclose(F, np.rint(F), atol=1.0e-10)
    assert np.max(F.sum(1)) <= 4.0 + 1.0e-9
    assert np.max(F @ flight.rig.bank.hoses.T) <= 1.0 + 1.0e-9
    assert np.sum(F) * 10.0 / (G0 * ISP) == pytest.approx(flight.stats["fuel_kg"])
    assert np.max(F[a["t"] >= flight.stats["fault_s"], -2]) == 0.0


def test_browser_invalid_inputs():
    for params in (
        {"offset": [0.0, 0.0, 0.0]},
        {"offset": [0.0, 4.0, 0.0]},
        {"pose": "bend", "offset": [0, 0.2, 0]},
        {"offset": [np.nan, 0.0, 0.0]},
        {"offset": [0.2, 0.0, 0.0], "mount": "bad"},
    ):
        with pytest.raises(ValueError):
            web(params)
    with pytest.raises(ValueError):
        unit([0, 0, 0])


def test_benchmark_controls_and_time_step_stability():
    flights = list(csv.DictReader((OUT / "flights.csv").read_text().splitlines()))
    names = {r["case"] for r in flights}
    assert names == set(cases())
    assert {r["case"] for r in flights if r["arrived"] == "False"} == set(FAILED)
    check = list(csv.DictReader((OUT / "refinement.csv").read_text().splitlines()))
    assert {r["case"] for r in check} == names
    assert max(float(r["hold_error_deg"]) for r in check) < 1.0e-5
    assert max(float(r["hold_position_m"]) for r in check) < 1.0e-6
    stats = json.loads((OUT / "audit.json").read_text())
    assert stats["translations"]["arrived"] == stats["translations"]["count"] == 532
    assert stats["rapid"]["max_point_s"] <= stats["rapid"]["bound_s"]
    assert stats["rays"] > 75000


def test_simultaneous_force_and_torque_certificates():
    from ambac.omni_coupled import envelope, reserve

    wide = json.loads((OUT / "wide_combined.json").read_text())
    rng = np.random.default_rng(316)
    for mount, request in [("arm", 5.0), ("off", 3.0)]:
        rig, supply = make(mount)
        q, _ = stance(rig, "mixed")
        geom = rig.geometry(q, extra=0.025, degrees=7.0)
        lp = geom.allocator(supply)
        block = wide[mount]
        assert reserve(block["lines"], request) >= 1.0
        assert reserve(block["lines"], block["rM"] + 0.01) is None
        assert reserve(block["lines"], 0.0) == pytest.approx(lp.ball()["lower"], abs=1.0e-6)
        assert block["rM"] == pytest.approx(lp.ball(True)["lower"], abs=1.0e-6)
        if mount == "off":
            checked = envelope(lp)
            np.testing.assert_allclose(checked["frontier"], block["frontier"], atol=1.0e-6)
        for _ in range(16):
            w = np.r_[unit(rng.normal(size=3)), request * unit(rng.normal(size=3))]
            u = lp.solve(w)
            np.testing.assert_allclose(np.r_[geom.force @ u, geom.moment @ u], w, atol=1.0e-6)
            check_levels(geom, supply, u)
            if mount == "off":
                assert not np.any(u[-2:])


def test_same_pulse_slots_with_lower_error_after_joint_correction():
    rows = []
    slots = []
    for k in ("binary", "fine", "quiet"):
        path = OUT / "flights" / ("omni_" + k)
        s = json.loads(path.with_suffix(".json").read_text())["stats"]
        with np.load(path.with_suffix(".npz")) as a:
            F = np.linalg.norm(a["jet_force"].reshape(len(a["t"]), 26, 3), axis=-1)
            slots.append(F > 500)
            duration = s["total_s"]
            dt = np.diff(a["t"][a["t"] < duration - 1.0e-6])
            np.testing.assert_allclose(dt, 0.005, atol=1.0e-9)
            assert np.max(abs(F - 1000 * slots[-1])) < 1.0e-7
            assert np.sum(slots[-1]) * 5 / (G0 * ISP) == pytest.approx(s["fuel_kg"])
        rows.append(s)
    a, b, c = rows
    assert np.array_equal(slots[0], slots[1]) and np.array_equal(slots[0], slots[2])
    assert not a["arrived"] and b["arrived"] and c["arrived"]
    assert 0.0 < b["work_kJ"] < c["work_kJ"]
    assert c["peak_tracking_deg"] < 0.05 * b["peak_tracking_deg"]
    assert max(b["hold_position_m"], c["hold_position_m"]) < a["hold_position_m"] / 50
    assert min(b["plume_lower_m"], c["plume_lower_m"]) >= GUARD


def test_terminal_linearization_on_frozen_pulses():
    from ambac.omni_trim import WINDOWS, adjusted, sensitivity, terminal

    source = pulsed(10.0)
    J = sensitivity(source)
    assert np.linalg.matrix_rank(J) == 12
    coeff = np.random.default_rng(73).normal(size=(len(WINDOWS) + 1, 20)) * 1.0e-5
    plus = adjusted(source, coeff)
    minus = adjusted(source, -coeff)
    response = (terminal(plus) - terminal(minus)) * 0.5
    analytic = J @ coeff.ravel()
    for k in range(0, 12, 3):
        ds = slice(k, k + 3)
        assert (
            np.linalg.norm(response[ds] - analytic[ds]) < 0.004 * np.linalg.norm(analytic[ds]) + 1.0e-10
        )


def test_half_turn_reverses_inertial_thrust_without_reversing_body_valves():
    goal = Rotation.from_rotvec([0, 0, np.pi])
    flight = move("rapid", warm=True, goal=goal)
    s = flight.stats
    assert s["cycles"] == 2 and s["arrived"]
    assert s["burn"]["push"][-2:] == pytest.approx([1.0, 0.0])
    np.testing.assert_allclose(s["burn"]["push"], s["burn"]["brake"], atol=1e-8)
    a, b, c, d = flight.runs
    for turn in b, c:
        assert not np.any(turn.data["jet_force"])
        assert turn.stats["final_omega_deg_s"] < 1e-5
        assert turn.stats["joint_closure_deg"] < 1e-5
        np.testing.assert_allclose(turn.data["com_vel"][-1], a.data["com_vel"][-1], atol=1e-7)
    force = [r.data["jet_force"][0].reshape(26, 3).sum(axis=0) for r in (a, d)]
    assert force[0][1] < -1600
    np.testing.assert_allclose(force[0], -force[1], atol=1e-3)
    assert s["hold_error_deg"] < 1.0e-5 and s["hold_position_m"] < 1.0e-6
    rec, data = measured(flight)
    assert [r["cycle"] for r in rec["stages"] if r["phase"] == "turn"] == [1, 2]
    assert not np.any(data["jet_force"][np.isin(data["stage"], [1, 2])])


def test_repeated_turn_cost_and_inertial_target_regression():
    stats = json.loads((OUT / "flights/omni_reveco.json").read_text())["stats"]
    # Integrating actual motor effort should agree with scaled, closed-loop timing.
    assert stats["cycles"] == 2
    assert stats["cost"] == pytest.approx(stats["burn"]["cost"], rel=1e-4)
    assert stats["cost"] == pytest.approx(
        Weights().loss(stats["fuel_kg"], 1000 * stats["work_kJ"], stats["total_s"])
    )
    rotations = list(csv.DictReader((OUT / "rotations.csv").read_text().splitlines()))
    assert len(rotations) == 140 and all(r["arrived"] == "True" for r in rotations)
    assert {r["cycles"] for r in rotations} == {"1", "2"}
    assert max(float(r["drift_velocity_m_s"]) for r in rotations) < 1e-6
    assert sum(float(r["rotation_deg"]) > 179.99999 for r in rotations) >= 28


def test_arbitrary_start_in_simultaneous_feedback_with_preparation():
    from ambac.omni import plan
    from ambac.spatial import rotation

    start = Rotation.from_euler("ZYX", [135, -86, 27], degrees=True)
    goal = start * Rotation.from_rotvec([0.074, -0.012, 0.034])
    delta = [0.07, -0.09, 0.10]
    f = plan("mixed", "arm", delta, start=start, goal=goal, warm=False, mode="servo")
    assert [stage["phase"] for stage in f.stages] == ["prepare", "guided"]
    assert f.stats["arrived"] and f.stats["prep_s"] > 3.0
    assert (goal.inv() * rotation(f.stats["goal"])).magnitude() < 1e-9
    assert abs(f.feedback[0]["t"] - f.stats["prep_s"]) < 1e-8
    assert f.stats["total_s"] == pytest.approx(f.stats["prep_s"] + f.stats["route_s"] + 3.0)
    _, data = measured(f)
    np.testing.assert_allclose(data["com"][-1] - data["com"][0], delta, atol=1e-6)


def test_browser_maneuver_modes():
    for invalid in (
        {"mode": "bad"},
        {"goal": [0, 0]},
        {"goal": [0, 0, 0, 0]},
        {"mode": "servo", "balanced": True},
    ):
        with pytest.raises(ValueError):
            web(dict(pose="rapid", offset=[0, -0.2, 0], **invalid))
    servo = web(
        dict(mode="servo", pose="mixed", offset=[0.1, -0.1, 0.1], goal=[0.5, 0.7, 1.0], warm=True)
    )
    assert servo["stats"]["arrived"] and servo["stats"]["kind"] == "feedback"
    assert servo["stats"]["goal_zyx"] == pytest.approx([0.5, 0.7, 1.0])


def test_selection_vs_direction_distance_and_single_failures():
    from ambac.omni_policy import switches

    # At a pairwise intersection both policies must give the same time.
    result = switches({"home": (0.0, 3.0), "deploy": (0.5, 2.0), "slow": (1.0, 4.0)})
    assert [x["stance"] for x in result] == ["home", "deploy"]
    assert result[0]["upper_m"] == pytest.approx(0.25)
    assert result[1]["lower_m"] == pytest.approx(0.25)
    measured = json.loads((OUT / "policy.json").read_text())
    assert measured["trials"] == 110 and measured["max_clock_error_s"] < 1e-6
    recs = list(csv.DictReader((OUT / "stopping.csv").read_text().splitlines()))
    assert len(recs) == 55
    for item in measured["choices"]:
        values = [item[k] for k in ("lower_m", "upper_m")]
        states = ("no_left", "no_right") if item["state"] == "either_loss" else (item["state"],)
        for d in [*values, np.mean(values)]:
            k = "k" if item["direction"] == "all" else "side_k"
            options = {}
            for r in recs:
                if r["state"] not in states or (r["only_warm"] == "True" and not item["warm"]):
                    continue
                time = (0.0 if item["warm"] else float(r["prep_s"])) + np.sqrt(d) * float(r[k])
                options[r["stance"]] = max(options.get(r["stance"], 0.0), time)
            assert options[item["stance"]] == pytest.approx(min(options.values()))
            assert min(options.values()) == pytest.approx(item["prep_s"] + item["k"] * np.sqrt(d))


@pytest.mark.parametrize(("key", "port"), [("no_left", 0), ("no_right", 1)])
def test_web_one_disabled_port_is_held_shut(key, port):
    trial = web(dict(pose="rapid", mount=key, warm=False, offset=[0.0, -0.2, 0.0]))
    assert trial["stats"]["arrived"]
    frames = np.array(trial["frames"])
    assert np.all(frames[:, 95 + port] == -2)
    assert np.all(frames[:, 87 + port] == 0.0)
