"""Measured-state, event jumps and physical collision regression tests."""

# ruff: noqa: E402
import json
from copy import deepcopy

import mujoco as mj
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import D2R
from ambac.twin.condition import assemble, template
from ambac.twin.contact import interfaces
from ambac.twin.contact_coast import compare
from ambac.twin.contact_study import approach
from ambac.twin.controller import NoSolution, Request, Snapshot, measured_momentum, record_state, solve
from ambac.twin.design_data import ORDER
from ambac.twin.feedback import Feedback
from ambac.twin.feedback_flight import rollout
from ambac.twin.impact import event
from ambac.twin.passive_study import example
from ambac.twin.state_study import moving


def test_request_checks():
    default = dict(state=dict(vehicle="rx78"))
    for change in (
        dict(velocity_m_s=[0, 1]),
        dict(com_m=[1, True, 0]),
        dict(attitude_wxyz=[0.2, 0, 0, 0]),
        dict(omega_body_deg_s=[9, np.nan, 0]),
        dict(ports=dict(main_r=1.001)),
        dict(joints=dict(fake={})),
        dict(limbs=dict(left_leg="stuck")),
        dict(joints=dict(knee_l=dict(state="locked", rate_deg_s=1))),
        dict(joints=dict(knee_l=dict(rate_deg_s=200))),
        dict(joints=dict(knee_l=dict(effort_scale=0))),
        dict(joints=dict(knee_l=dict(state="passive", effort_scale=0.2))),
        dict(joints=dict(knee_l=dict(damping_Nm_s=500))),
        dict(limbs=dict(left_leg="missing"), ports=dict(sole1_l=0.8)),
        dict(limbs=dict(left_arm="missing"), joints=dict(elbow_l=dict(angle_deg=50))),
    ):
        with pytest.raises(ValueError):
            Request.parse(dict(state={**default["state"], **change}))
    for opt in (
        dict(closed="yes"),
        dict(emergency=1),
        dict(self_contact="ignore"),
        dict(bounds=dict(fuel_kg=-2)),
        dict(mode="assist", closed=True),
        dict(weights=dict(time=0, fuel=0, work=0, travel=0)),
    ):
        with pytest.raises(ValueError):
            Request.parse(dict(**default, options=opt))
    with pytest.raises(ValueError):
        Request.parse(dict(**default, goal=dict(attitude_zyx_deg=[0] * 3, relative_rotvec_deg=[1] * 3)))


@pytest.mark.parametrize("key", ORDER)
def test_latched_pose_and_missing_mass(key):
    c = assemble(key, joints=dict(elbow_l=dict(angle_deg=36.0)))
    fixed = assemble(key, joints=dict(elbow_l=dict(angle_deg=36.0, state="locked")))
    damaged = assemble(key, limbs=dict(left_arm="missing"))
    r = c.vehicle("native")
    f = fixed.vehicle("native")
    x, y = r.at(c.q), f.at(fixed.q)
    assert fixed.plant.model.nv == c.plant.model.nv - 1
    assert r.mass == pytest.approx(f.mass)
    assert r.mass > damaged.plant.gross
    assert not damaged.absent.intersection(p.link for p in damaged.plant.ports)
    assert np.allclose(x.c, y.c, atol=1e-10)
    assert np.allclose(x.B, y.B, atol=1e-10)
    assert np.allclose(r.d.geom_xpos, f.d.geom_xpos, atol=1e-10)
    assert np.allclose(r.d.geom_xmat, f.d.geom_xmat, atol=1e-10)
    assert np.allclose(r.M[:6, :6], f.M[:6, :6])
    assert len(template(key).joints) == len(c.table)
    assert damaged.plant is not template(key)


@pytest.mark.parametrize("key", ORDER)
def test_body_internal_momentum_and_restart(key):
    job = moving(key, "lost")
    job["state"].update(com_m=[23.0, -40.0, 8.0], velocity_m_s=[2.4, -8.0, 5.5])
    job["goal"] = dict(velocity_m_s=[1.0, -2.0, 3.0], relative_rotvec_deg=[3.0, -1.0, 1.0])
    r = Request.parse(job)
    plant = r.craft.vehicle()
    x = Snapshot.start(r, plant)
    h = measured_momentum(plant, x)
    assert np.allclose(x.com, r.position)
    assert np.allclose(x.v + r.cruise, r.velocity)
    assert not np.allclose(x.vel[:3], x.v)
    assert np.allclose(x.H, r.attitude.apply(np.add(h["locked_body_Nms"], h["limb_body_Nms"])))
    assert np.linalg.norm(h["limb_body_Nms"]) > 50
    r2 = Request.parse(r.export())
    y = Snapshot.start(r2, r2.craft.vehicle())
    assert np.allclose(y.pos, x.pos)
    assert np.allclose(y.vel, x.vel)
    assert np.allclose(y.H, x.H)


# These historical input cases have fixed inertial, valve or impact values.
# Pin the original plant explicitly instead of adding those valves to the new rig.
def test_knee_carries_momentum_even_when_body_is_at_rest():
    h = []
    for sign in (-1, 1):
        job = dict(
            state=dict(vehicle="rx78", joints=dict(knee_l=dict(angle_deg=42, rate_deg_s=20 * sign))),
            options=dict(mode="ambac"),
        )
        f = Feedback(job)
        x = f.start
        h.append(x.H)
        assert np.linalg.norm(x.H) == pytest.approx(63125.657, abs=0.01)
        assert not np.any(x.w)
        with pytest.raises(NoSolution, match="angular momentum"):
            f.step(x.q, x.dq, x.R, x.w, x.v)
        with pytest.raises(NoSolution, match="momentum"):
            solve(job)
    assert np.allclose(h[0], -h[1])
    with pytest.raises(NoSolution, match="momentum"):
        solve(dict(state=dict(vehicle="ball", velocity_m_s=[1, 0, 0]), options=dict(mode="ambac")))


def test_zero_total_momentum_allows_nonzero_spin_and_no_propellant(tmp_path):
    c = assemble("rx78", joints=dict(knee_l=dict(angle_deg=42, rate_deg_s=20)))
    w = np.asarray(c.info(c.vehicle(), c.q)["rate_map"]) @ c.dq
    velocity = [3, -1, 0.2]
    job = dict(
        state=dict(
            **c.snapshot(c.q, c.dq),
            attitude_zyx_deg=[116, 58, -30],
            com_m=[8, -6, -2],
            velocity_m_s=velocity,
            omega_body_deg_s=(w / D2R).tolist(),
        ),
        goal=dict(relative_rotvec_deg=[1, -1, 0.6], velocity_m_s=velocity),
        options=dict(
            mode="ambac", vectoring="off", self_contact="avoid", bounds=dict(fuel_kg=0, min_margin=0.03)
        ),
    )
    result = solve(job)
    assert result.report["initial_momentum"]["total_norm_Nms"] < 1e-5
    assert result.report["chosen"]["capture_s"] > 0
    x = result.trajectory
    assert not x["u"].any()
    assert np.allclose(x["velocity"], velocity, atol=1e-8)
    assert np.allclose(x["com"] - x["com"][0], x["t"][:, None] * velocity, atol=1e-7)
    assert np.all(np.diff(x["t"]) > 0)
    assert x["qvel"][0, 6 + c.mask.index(11)] == pytest.approx(20 * D2R)
    assert max(abs(x["energy"] - x["energy"][0] - x["integrals"][:, 6])) < 0.2
    result.save(tmp_path)
    saved = json.loads((tmp_path / "next_state.json").read_text())
    nxt = Request.parse(dict(state=saved))
    measured = Snapshot.start(nxt, nxt.craft.vehicle())
    assert np.allclose(measured.pos, x["qpos"][-1])
    assert np.allclose(measured.vel, x["qvel"][-1])
    assert np.allclose(measured.H, x["H"][-1], atol=1e-7)
    mid = record_state(c, x, 12)
    assert mid["joints"]["knee_l"]["rate_deg_s"] != 0
    with pytest.raises(ValueError):
        record_state(assemble("ball"), x, 12)
    with pytest.raises(ValueError):
        record_state(c, {**x, "velocity": x["velocity"] + 1}, 12)


def test_zero_move_and_budget_rejections():
    j = dict(
        state=dict(vehicle="ball", limbs={"left_arm": "locked", "right_arm": "locked"}),
        options=dict(search="fast"),
    )
    s = solve(j)
    assert s.report["before"]["rank"] == 0
    assert s.report["chosen"]["name"] == "ambac-hold"
    assert not s.trajectory["u"].any()
    assert s.trajectory["tau"].shape[1] == 0
    j.update(
        goal=dict(relative_rotvec_deg=[3, 2, 1]), options=dict(mode="rcs", bounds=dict(time_s=0.01))
    )
    with pytest.raises(NoSolution, match="Timeout"):
        solve(j)


@pytest.mark.parametrize("key", ORDER)
def test_feedback_qp_matches_independent_mujoco(key):
    job = moving(key, "lost")
    f = Feedback(job)
    x = f.start
    r = f.rig
    disabled = r.names[np.flatnonzero(r.usable)[0]]
    u = f.step(x.q, x.dq, x.R, x.w, x.v, disabled=[disabled])
    assert np.all(u.levels >= 0) and np.all(u.levels <= r.caps + 1e-6)
    assert u.levels[r.names.index(disabled)] == 0.0
    assert u.levels[r.aux].sum() <= r.bank
    assert np.all(abs(u.torque) <= r.effort)
    m = r.m
    d = mj.MjData(m)
    x.load(m, d)
    mj.mj_fwdPosition(m, d)
    r.fire(d, u.levels)
    d.ctrl[:] = u.torque
    mj.mj_forward(m, d)
    assert np.allclose(d.qacc[3:6], u.alpha, atol=1e-8)
    assert np.allclose(d.qacc[6:], u.ddq, atol=1e-8)
    assert np.allclose(r.at(x.q).B[:3] @ u.levels / r.mass, u.accel_body)
    with pytest.raises(ValueError):
        f.step(x.q, x.dq[:-1], x.R, x.w, x.v)


def test_latching_and_detachment_conserve_momentum_without_resetting_speed():
    state = dict(
        vehicle="rx78",
        attitude_zyx_deg=[70, -21, 40],
        omega_body_deg_s=[-2, 3, 6],
        com_m=[41, -11, 8],
        velocity_m_s=[3, 2, 4],
        joints=dict(
            knee_l=dict(angle_deg=42, rate_deg_s=20), elbow_r=dict(angle_deg=50, rate_deg_s=-18)
        ),
    )
    started = deepcopy(state)
    x = event(state, dict(locked=["knee_l"]))
    assert x["latch_loss_J"] > 100 and x["detached_kg"] == 0
    assert x["state"]["joints"]["knee_l"]["rate_deg_s"] == 0
    assert np.linalg.norm(x["base_velocity_change"]) > 0.001
    assert np.allclose(x["state"]["velocity_m_s"], state["velocity_m_s"])
    y = event(state, dict(missing=["left_leg"]))
    assert y["detached_kg"] > 10000 and abs(y["latch_loss_J"]) < 1e-6
    assert np.linalg.norm(y["com_jump_m"]) > 0.1
    assert not np.any(y["base_velocity_change"])
    assert "sole1_l" not in Request.parse(dict(state=y["state"])).craft.vehicle().names
    z = event(
        state,
        dict(
            locked=["elbow_r"],
            missing=["left_leg"],
            impulse=dict(
                link="hull",
                point_local_m=[1, -1, 0],
                linear_Ns=[234, -856, 161],
                angular_Nms=[33, -71, 61],
            ),
        ),
    )
    for r in (x, y, z):
        assert (
            max(r[k] for k in ("P_error_Ns", "H_error_Nms", "energy_error_J", "constraint_error")) < 1e-5
        )
    assert state == started
    with pytest.raises(ValueError):
        event(state, dict(missing=["left_arm"], locked=["elbow_l"]))


def test_symmetric_valves_dont_fire_after_shutdown_and_disabled_jet_carries_over(tmp_path):
    job = dict(
        state=dict(vehicle="zeong", velocity_m_s=[0.05, -0.04, 0.02]),
        goal=dict(velocity_m_s=[0.05, -0.04, 0.022]),
        options=dict(mode="rcs", vectoring="off", bounds=dict(time_s=12)),
    )
    result = rollout(job, disable={0.08: ["chest_r"]})
    s = result.report
    z = result.series
    i = s["port_names"].index("chest_r")
    assert not z["u"][8:, i].any()
    assert s["next_state"]["ports"]["chest_r"] == 0
    assert np.allclose(z["velocity"][0], job["state"]["velocity_m_s"])
    assert np.allclose(z["velocity"][-1], job["goal"]["velocity_m_s"], atol=1e-5)
    off = z["t"] >= s["cutoff_s"]
    assert not z["tau"][off].any() and not z["u"][off].any()
    assert max(abs(z["energy"] - z["energy"][0] - z["integrals"][:, 6] - z["integrals"][:, 8])) < 1e-4
    result.save(tmp_path)
    assert (tmp_path / "model.json").is_file()
    assert not (tmp_path / "plant.xml").exists()
    with pytest.raises(ValueError):
        rollout(job, disable={0.013: ["chest_l"]})


def test_activated_contacts_keep_valid_pairs_but_skip_permanent_overlaps():
    real = assemble("rx78", physical=True)
    m = real.plant.model
    assert m.npair == 79 and not (m.opt.disableflags & int(mj.mjtDisableBit.mjDSBL_CONTACT))
    pairs = {
        tuple(sorted((m.geom(a).name, m.geom(b).name)))
        for a, b in zip(m.pair_geom1, m.pair_geom2, strict=True)
    }
    assert len(interfaces("rx78")) == 6
    assert not pairs.intersection(interfaces("rx78"))
    assert ("collision_foot_l_0", "collision_foot_r_0") in pairs
    assert ("collision_fore_l_0", "collision_thigh_l_0") in pairs
    assert ("collision_hull_1", "collision_upper_l_0") in pairs
    assert not any(
        "fore_l" in s
        for pair in _geom_names(assemble("rx78", physical=True, limbs={"left_arm": "missing"}))
        for s in pair
    )
    assert template("rx78").model.npair == 0


def _geom_names(craft):
    m = craft.plant.model
    return [(m.geom(a).name, m.geom(b).name) for a, b in zip(m.pair_geom1, m.pair_geom2, strict=True)]


def test_unpowered_impact_transmits_motion_without_external_impulse():
    x = compare(approach("rx78", "arm", 28))
    a = x.report
    c = a["contact"]
    assert 2500 < c["normal_Ns"] < 2850 and c["count"] >= 1
    assert c["work_J"] < -3000 and abs(a["energy_change_J"] - c["work_J"]) < 0.1
    assert min(np.linalg.norm(c["per_geom_Ns"], axis=1)[[5, 8]]) > 1400
    assert np.linalg.norm(c["net_impulse_Ns"]) < 1e-8
    assert np.linalg.norm(c["net_moment_Nms"]) < 1e-8
    assert a["peak_body_spin_effect_deg_s"] > 0.4 and a["peak_hinge_effect_deg_s"] > 15
    assert max(a["P_error_Ns"], a["H_error_Nms"]) < 0.002
    assert a["unobserved_replay_error"] < 1e-9
    assert abs(a["no_contact_energy_change_J"]) < 0.001
    assert not np.any(x.series["contact_Ns"][:100])


def test_solve_contact_uses_real_state_and_two_resolutions():
    from ambac.twin.contact_ambac import balanced

    job = approach("zaku", "arm", 12)
    result = solve(balanced(job))
    m = result.report
    assert m["chosen"]["name"] == "feedback-allow"
    assert 1100 < m["chosen"]["collision_impulse_Ns"] < 1450
    assert abs(m["chosen"]["collision_impulse_Ns"] / m["refined"]["collision_impulse_Ns"] - 1) < 0.002
    assert m["chosen"]["target_error_deg"] < 0.001
    assert m["refined"]["max_H_error_Nms"] < 0.002
    assert result.trajectory["qvel"][0, 7] == pytest.approx(-12 * D2R)


@pytest.mark.parametrize("brake", [True, False])
def test_disconnected_motor_moves_but_never_exerts_torque(brake):
    job = example("ball", "elbow_l", brake)
    f = Feedback(job)
    x = f.start
    r = f.rig
    i = 2
    assert r.passive[i] and r.m.actuator_gear[i, 0] == 0
    u = f.step(x.q, x.dq, x.R, x.w, x.v)
    assert u.torque[i] == 0
    m = r.m
    d = mj.MjData(m)
    x.load(m, d)
    mj.mj_fwdPosition(m, d)
    r.fire(d, u.levels)
    d.ctrl[:] = u.torque
    d.ctrl[i] = 1e4
    mj.mj_forward(m, d)
    assert d.qfrc_actuator[6 + i] == 0
    assert np.allclose(d.qacc[6:], u.ddq, atol=1e-8)
    assert bool(d.qfrc_passive[6 + i] < 0) == brake
    assert Request.parse(f.req.export()).craft.passive[i]


def test_disconnected_midstroke_is_a_continuous_transition():
    state = dict(
        vehicle="rx78",
        joints=dict(elbow_l=dict(angle_deg=37, rate_deg_s=21)),
        omega_body_deg_s=[-10, 6, -2],
        velocity_m_s=[1.2, 3.0, -4.0],
    )
    changed = event(state, dict(passive=["elbow_l"], ports=dict(shoulder_aft_r=0.5)))
    assert changed["disconnected_joints"] == ["elbow_l"]
    axis = changed["state"]["joints"]["elbow_l"]
    assert axis["state"] == "passive" and axis["rate_deg_s"] == pytest.approx(21)
    assert np.allclose(changed["base_velocity_change"], 0, atol=1e-10)
    assert np.allclose(changed["before_H_Nms"], changed["after_H_about_own_com_Nms"])
    assert changed["after_energy_J"] == pytest.approx(changed["before_energy_J"])
    assert changed["state"]["ports"]["shoulder_aft_r"] == 0.5
    with pytest.raises(ValueError):
        event(
            changed["state"],
            dict(passive=["elbow_r"], missing=["left_leg"], ports=dict(shoulder_aft_r=0.9)),
        )


def test_frictionless_normal_only_model_roundtrips():
    from ambac.twin.contact_coast import release

    job = approach("rx78", "arm", 28)
    job["options"].update(
        contact_law=dict(friction=0.0, time_constant_s=0.006), contact_response="natural"
    )
    request = Request.parse(job)
    rig = request.craft.vehicle()
    assert np.all(rig.m.pair_dim == 1)
    assert np.allclose(rig.m.pair_solref[:, 0], 0.006)
    back = Request.parse(request.export())
    assert back.craft.contact_law == request.craft.contact_law
    assert back.contact_response == "natural"
    coast = release(job, 0.04)
    c = coast.report["contact"]
    assert c["friction"] == 0.0 and c["time_constant_s"] == 0.006
    assert c["normal_Ns"] > 2200 and coast.report["transfer"]["max_subtree_P_error_Ns"] < 0.002
    for opt in (
        dict(contact_law=dict(friction=-1)),
        dict(contact_law=dict(time_constant_s=0.0)),
        dict(contact_law=dict(damping_ratio=float("nan"))),
        dict(contact_law={}, self_contact="avoid"),
        dict(contact_response="none"),
        dict(passive_policy="coast", closed=True),
    ):
        with pytest.raises(ValueError):
            Request.parse(dict(state=dict(vehicle="rx78"), options=opt))


def test_joint_reaction_is_observed_even_on_opposite_arm():
    x = compare(approach("rx78", "arm", 28))
    channels = x.series
    links = x.report["transfer"]["links"]
    ids = {v["joint"]: i for i, v in enumerate(links)}
    i = ids["shoulder_pitch_r"]
    assert not channels["direct_impulse"][:, i].any()
    assert np.linalg.norm(channels["extra_parent_impulse"][-1, i, 3:]) == pytest.approx(
        89.3914, abs=0.01
    )
    l = ids["shoulder_pitch_l"]
    assert np.linalg.norm(channels["extra_parent_impulse"][-1, l, 3:]) == pytest.approx(
        1068.8911, abs=0.01
    )
    assert not links[i]["direct_norm_Ns"]
    assert x.report["transfer"]["max_direct_error"] < 1.0e-6
    assert not np.any(channels["extra_parent_impulse"][:220])
    # The left forearm is a leaf. Changes of leaf momentum have only two
    # contributions here, contact on the forearm and force through its elbow.
    leaf = ids["elbow_l"]
    err = channels["subtree_delta"] - channels["direct_impulse"] - channels["parent_impulse"]
    assert np.max(abs(err[:, leaf])) < 0.002


def test_peak_compression_can_be_resumed_in_emergency():
    from ambac.twin.contact_coast import release

    job = approach("rx78", "leg", 28)
    a = release(job)
    pos = int(np.argmax(a.series["max_depth_m"]))
    state = record_state(Request.parse(job).craft, a.series, pos)
    with pytest.raises(ValueError, match="penetration|speed"):
        Request.parse(dict(state=state, options=dict(self_contact="allow")))
    job["state"] = state
    tail = release(job, a.series["t"][-1] - a.series["t"][pos])
    for k in ("qpos", "qvel", "H"):
        np.testing.assert_allclose(tail.series[k], a.series[k][pos:], atol=1e-6, rtol=0)
    imp = a.series["contact_Ns"]
    assert tail.report["contact"]["normal_Ns"] == pytest.approx(imp[-1] - imp[pos], abs=1e-4)


@pytest.mark.parametrize("key", ("rx78", "zaku"))
@pytest.mark.parametrize("resolution", (1, 2))
def test_foot_impact_stays_within_bearing_travel(key, resolution):
    from ambac.twin.contact_coast import release

    job = approach(key, "leg", 28)
    low, high = Request.parse(job).craft.vehicle().range
    run = release(job, resolution=resolution)
    assert run.report["contact"]["normal_Ns"] > 0
    q = run.series["qpos"][:, 7:]
    assert (low <= q).all() and (q <= high).all()


def test_contact_can_be_recovered_with_zero_jets_when_momentum_balanced():
    from ambac.twin.contact_ambac import balanced

    job = approach("rx78", "arm", 28)
    job["options"].update(mode="ambac")
    with pytest.raises(NoSolution, match="angular momentum"):
        rollout(job)
    result = rollout(balanced(job))
    r = result.report
    assert r["initial_momentum"]["total_norm_Nms"] < 1e-6
    assert r["fuel_kg"] == 0.0 and not result.series["u"].any()
    assert r["contact"]["normal_Ns"] > 2000 and r["target_error_deg"] < 0.001
    assert not result.series["integrals"][:, :6].any()


def test_template_and_step_are_sensor_driven():
    from ambac.twin.feedback import command, request_template

    job = request_template("ball")
    job["state"]["joints"]["elbow_l"].update(state="passive", rate_deg_s=2, effort_scale=0)
    job["state"]["ports"]["rcs_aux_14"] = 0
    cmd = command(job)
    assert cmd["self_contact"] == "allow"
    assert cmd["momentum"]["total_norm_Nms"] > 1
    assert cmd["joints"]["elbow_l"]["passive"]
    assert cmd["joints"]["elbow_l"]["torque_Nm"] == 0
    assert cmd["ports"]["rcs_aux_14"]["thrust_N"] == 0
    json.dumps(cmd, allow_nan=False)
