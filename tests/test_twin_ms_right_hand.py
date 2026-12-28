"""Equipment in the public state, in an impact and through the next flight."""

# ruff: noqa: E402

import json
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.condition import assemble, template
from ambac.twin.controller import Request, record_state
from ambac.twin.impact import event
from ambac.twin.ms_cargo import GROUPS, MASS, OUT
from ambac.twin.ms_trim import FLIGHT

ITEMS = [(key, name) for key, group in GROUPS.items() for name in group if name != "chain"]


def read(path):
    return json.loads(path.read_text())


@pytest.mark.parametrize("key,item", ITEMS)
def test_state_carries_the_same_registered_mass_and_geometry(key, item):
    profile = key + FLIGHT[key][0]
    load = dict(item=item, mass_kg=MASS)
    bare = template(profile)
    req = Request.parse(dict(state=dict(vehicle=profile, right_hand=load)))
    craft = req.craft
    path = OUT / key / item
    model = mj.MjModel.from_xml_path(str(path / (key + ".xml")))
    assert craft.plant.gross == pytest.approx(bare.gross + MASS)
    assert craft.plant.model.ngeom == bare.model.ngeom + 6
    assert craft.plant.model.npair == model.npair
    for field in ("geom_pos", "geom_size", "body_mass", "body_ipos", "body_inertia", "body_iquat"):
        np.testing.assert_allclose(
            getattr(craft.plant.model, field), getattr(model, field), atol=1.0e-10
        )
    np.testing.assert_allclose(craft.spec["mass_kg"], craft.plant.gross)
    assert craft.spec["links"]["fore_r"]["mass"] == pytest.approx(bare.blocks["fore_r"]["mass"] + MASS)
    assert req.export()["state"]["right_hand"] == load
    with np.load(path / "loaded.npz") as f:
        state = record_state(craft, f, 150)
        assert state["right_hand"] == load
        assert abs(state["joints"]["elbow_r"]["rate_deg_s"]) > 10
        with pytest.raises(ValueError):
            record_state(assemble(profile), f, 150)
    assert Request.parse({"state": state}).craft.right_hand == load
    assert craft.info(craft.vehicle(), craft.q)["right_hand"] == load
    assert "right_hand" not in Request.parse(dict(state=dict(vehicle=profile))).export()["state"]
    assert "payload_kg" not in template(profile).data


@pytest.mark.parametrize("key,item", ITEMS)
def test_arm_failure_transfers_the_load_exactly_once(key, item):
    profile = key + FLIGHT[key][0]
    state = dict(
        vehicle=profile,
        right_hand=dict(item=item, mass_kg=1750.0),
        omega_body_deg_s=[2.0, 1.3, 3.2],
        velocity_m_s=[1.2, -0.7, 0.3],
        joints=dict(elbow_r=dict(rate_deg_s=9.4)),
    )
    hit = dict(linear_Ns=[9200, -3500, 12100], point_local_m=[0.3, -0.4, 0.2])
    a = event(state, dict(locked=["elbow_r"], impulse=hit))
    b = event(state, dict(missing=["right_arm"], impulse=hit))
    left = event(state, dict(missing=["left_arm"], impulse=hit))
    assert a["state"]["right_hand"] == left["state"]["right_hand"] == state["right_hand"]
    assert a["after_kg"] == pytest.approx(a["before_kg"])
    assert a["latch_loss_J"] > 0
    assert "right_hand" not in b["state"]
    bare = assemble(profile)
    payload_free = assemble(profile, limbs={"right_arm": "missing"})
    assert b["detached_kg"] == pytest.approx(bare.plant.gross - payload_free.plant.gross + 1750)
    assert b["after_kg"] == pytest.approx(payload_free.plant.gross)
    c = Request.parse({"state": left["state"]}).craft
    assert c.info(c.vehicle(), c.q)["dropped_kg"] == pytest.approx(left["detached_kg"])
    for r in (a, b, left):
        assert max(r[k] for k in ("energy_error_J", "H_error_Nms", "P_error_Ns")) < 1.0e-5


@pytest.mark.parametrize(
    "state",
    [
        {"right_hand": None},
        {"right_hand": "rifle"},
        {"right_hand": {"item": "rifle"}},
        {"right_hand": {"item": "rifle", "mass_kg": 0}},
        {"right_hand": {"item": "rifle", "mass_kg": True}},
        {"right_hand": {"item": "rifle", "mass_kg": float("nan")}},
        {"right_hand": {"item": "rifle", "mass_kg": 1000, "location": [0.0, 0.0, 0.0]}},
        {"right_hand": {"item": "chain", "mass_kg": 1500}},
        {"right_hand": {"item": "axe", "mass_kg": 1500}},
        {"vehicle": "zeong_ms_wire"},
        {"vehicle": "rx78_ms"},
        {"limbs": {"right_arm": "missing"}},
        {"joints": {"elbow_r": {"state": "missing"}}},
    ],
)
def test_reject_impossible_or_incomplete_registration(state):
    base = dict(vehicle="rx78_ms_grille", right_hand=dict(item="rifle", mass_kg=1500.0))
    with pytest.raises(ValueError):
        Request.parse({"state": base | state})


def test_rate_guard_only_counts_integrated_motion_and_accumulates_the_tolerance():
    from ambac.twin.controller import NoSolution
    from ambac.twin.feedback_flight import InnerLoop

    craft = assemble("rx78_ms_grille", physical=True)
    guard = InnerLoop(craft.vehicle(), physical=True, emergency=True)
    for time, v, contact in [
        (0, 1.5, False),
        (0.01, 1.3, False),
        (0.02, 1.4, True),
        (0.03, 1.400006, False),
    ]:
        guard.accepted_rates(np.array([v, 0.9]), time, contact)
    assert guard.contact_growth == pytest.approx(0.1)
    assert guard.overspeed_until == 0.03
    with pytest.raises(NoSolution, match="increase of overspeed"):
        guard.accepted_rates(np.array([1.400012, 0.9]), 0.04, False)


def test_feedback_clock_is_distinct_from_the_integration_step():
    from ambac.twin.feedback import command
    from ambac.twin.feedback_flight import rollout

    state = dict(vehicle="zaku_ms_outer", right_hand=dict(item="axe", mass_kg=1500.0))
    for opts in [
        {"control_ms": 20},
        {"emergency": True, "control_ms": 10},
        {"saturate_torque": True},
        {"emergency": True, "saturate_torque": 1},
        {"emergency": True, "saturate_torque": True, "self_contact": "avoid"},
    ]:
        with pytest.raises(ValueError):
            Request.parse(dict(state=state, options=opts))
    job = dict(state=state, options=dict(emergency=True, saturate_torque=True, control_ms=20))
    req = Request.parse(job, online=True)
    assert req.export()["options"]["saturate_torque"]
    assert command(req.export())["period_s"] == pytest.approx(0.02)
    for grid in (1, 2):
        report = rollout(job, cut_at=0.02, resolution=grid).report
        assert report["step_s"] == pytest.approx(0.01 / grid)
        assert report["control_s"] == pytest.approx(0.02)
        assert report["ticks"] == 1
        assert report["saturation"]["active_s"] == 0
        assert report["next_state"]["right_hand"] == state["right_hand"]


def test_impact_recovery_rejects_unrealizable_motor_requests_and_records_edge_hits():
    root = OUT / "recovery"
    all_rows = read(root / "summary.json")
    assert len(all_rows) == 36
    assert sum(r["accepted"] for r in all_rows) == 17
    assert sum(r["brief_pass"] for r in all_rows) == 18
    for row in all_rows:
        path = root / row["machine"] / row["item"] / row["fault"] / row["pulse"]
        jump = read(path / "event.json")
        assert jump["starting_state"]["right_hand"] == dict(item=row["item"], mass_kg=MASS)
        assert jump["after_kg"] == row["mass_kg"]
        assert ("right_hand" in jump["state"]) == (row["fault"] != "loss")
        assert max(jump[k] for k in ("energy_error_J", "P_error_Ns", "H_error_Nms")) < 1.0e-5
        for grid in ("coarse", "refined"):
            run = read(path / (grid + ".json"))
            if row["pulse"] == "high":
                assert not run["passed"] and "motor overload" in run["reason"]
                assert not (path / "flight.npz").is_file()
                continue
            assert run["passed"] and run["surface"]["exposure"]["brief_ok"]
            assert run["next_state"].get("right_hand") == jump["state"].get("right_hand")
            if not row["accepted"]:
                assert (row["machine"], row["item"], row["fault"]) == ("zaku", "launcher", "loss")
                assert set(run["surface"]["hits"]) == {"measured/main_r/shin_r"}


def test_torque_saturation_actually_restricts_the_step_and_preserves_momentum():
    root = OUT / "saturation"
    records = read(root / "summary.json")
    assert len(records) == 18 and sum(r["accepted"] for r in records) == 12
    for r in records:
        path = root / r["machine"] / r["item"] / r["fault"] / "high"
        previous = OUT / "recovery" / r["machine"] / r["item"] / r["fault"] / "high"
        assert read(path / "event.json") == read(previous / "event.json")
        assert r["accepted"] == (r["fault"] != "loss")
        for grid in ("coarse", "refined"):
            info = read(path / (grid + ".json"))
            assert info["passed"] and info["control_s"] == 0.04
            a = info["saturation"]
            assert a["requested_fraction"] > 1.0 and a["applied_fraction"] == 1.0
            assert a["max_free_overspeed_growth"] <= 1.0e-5
            assert 0.0 < a["active_s"] < 0.04 and max(a["joint_s"].values()) <= a["active_s"] + 1.0e-10
            assert info["energy_error_J"] < 0.1
            assert max(info["H_error_Nms"], info["P_error_Ns"]) < 0.002
            assert info["hold_speed_m_s"] < 1.0e-5
            if r["fault"] == "loss":
                assert info["surface"]["exposure"]["jet_s"] > 2.0
                assert not info["surface"]["exposure"]["brief_ok"]
        req = Request.parse(read(path / "input.json"), online=True)
        assert req.saturate_torque
        with np.load(path / "flight.npz") as z:
            assert np.max(abs(z["tau"]) / req.craft.vehicle().effort[None]) <= 1.000001
            assert ("right_hand" in record_state(req.craft, z, -1)) == (r["fault"] != "loss")


@pytest.mark.parametrize("mode", ["mitigation", "clock20", "mitigation20"])
def test_faster_control_and_valve_masks_use_matched_incidents(mode):
    folder = OUT / mode
    rows = read(folder / "summary.json")
    fast = mode.endswith("20")
    assert len(rows) == 6 and sum(r["accepted"] for r in rows) == (4 if fast else 6)
    for r in rows:
        sub = Path(r["machine"]) / r["item"] / "loss" / "high"
        shot = folder / sub
        assert read(shot / "event.json") == read(OUT / "saturation" / sub / "event.json")
        valve = "rcs_pelvis" if r["machine"] == "rx78" else "main_r"
        if mode.startswith("mitigation"):
            assert read(shot / "input.json")["state"]["ports"][valve] == 0.0
        for grid in ("coarse", "refined"):
            info = read(shot / (grid + ".json"))
            if not info["passed"]:
                assert fast and r["machine"] == "zaku" and r["item"] == "launcher"
                assert info["reason"].startswith("Timeout")
                continue
            assert info["control_s"] == (0.02 if fast else 0.04)
            assert info["step_s"] == (0.01 if grid == "coarse" else 0.005)
            assert "right_hand" not in info["next_state"]
            if mode.startswith("mitigation"):
                assert info["next_state"]["ports"][valve] == 0.0
                if grid == "coarse":
                    with np.load(shot / "flight.npz") as z:
                        assert not z["u"][:, info["port_names"].index(valve)].any()
            if not fast:
                assert info["surface"]["clear"] and not info["surface"]["hits"]
