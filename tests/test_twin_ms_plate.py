"""The new right-hand loads and the separable left plate share a 21-axis state."""

# ruff: noqa: E402
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import D2R
from ambac.twin.condition import template
from ambac.twin.controller import Request, Snapshot
from ambac.twin.impact import event
from ambac.twin.ms_model import ROLL_PROFILE
from ambac.twin.payload import free_plate, split, update

STATE = dict(
    vehicle=ROLL_PROFILE,
    left_shield_kg=3000.0,
    right_hand=dict(item="rifle", mass_kg=1500.0),
)


def dynamic():
    return dict(
        STATE,
        com_m=[15.0, 9.0, -21.0],
        attitude_zyx_deg=[21.0, -42.0, 33.0],
        velocity_m_s=[0.6, -0.9, 1.2],
        omega_body_deg_s=[-6.0, 2.0, 4.5],
        joints=dict(
            shoulder_pitch_l=dict(angle_deg=-13.0, rate_deg_s=30.0),
            elbow_roll_l=dict(angle_deg=71.0, rate_deg_s=49.0),
            elbow_l=dict(angle_deg=59.0, rate_deg_s=-16.0),
            elbow_r=dict(rate_deg_s=6.0),
        ),
    )


@pytest.mark.parametrize("item", ["rifle", "launcher", "hilt"])
def test_moving_latch_matches_independent_mujoco_split(item, tmp_path):
    state = dict(dynamic(), right_hand=dict(item=item, mass_kg=1700.0))
    a = Request.parse(dict(state=state))
    x = event(state, dict(release_shield=True))
    b = Request.parse(dict(state=x["state"]))
    assert x["state"]["right_hand"] == state["right_hand"]
    assert "left_shield_kg" not in x["state"]
    assert not x["dropped_links"] and x["detached_kg"] == 3000
    assert not b.craft.left_shield_kg and a.craft.left_shield_kg == 3000
    assert a.craft.plant.gross == pytest.approx(64700)
    assert b.craft.plant.gross == pytest.approx(61700)
    assert a.craft.spec["payload_kg"] == pytest.approx(4700)
    assert b.craft.spec["payload_kg"] == pytest.approx(1700)
    assert a.craft.joints.keys() == b.craft.joints.keys()
    assert a.craft.q.shape == b.craft.q.shape == (21,)
    assert not template(ROLL_PROFILE).data.get("payload_kg")
    for req in (a, b):
        assert Request.parse(req.export()).export() == req.export()
    loaded, core = a.craft.vehicle(), b.craft.vehicle()
    expected = Snapshot.start(b, core)
    before = Snapshot.start(a, loaded)
    d = loaded.d
    d.qpos[:] = before.pos
    d.qvel[:] = before.vel
    update(loaded.m, d)
    plate = free_plate(a.craft.plant.parts["fore_l"][-1], tmp_path)
    retained, free, residual = split(loaded, d, core, plate)
    assert max(residual.values()) < 1.0e-6
    np.testing.assert_allclose(retained.qpos, expected.pos, atol=1.0e-10)
    np.testing.assert_allclose(retained.qvel, expected.vel, atol=1.0e-10)
    packet = x["shield"]
    np.testing.assert_allclose(free.qpos, np.r_[packet["com_m"], packet["attitude_wxyz"]], atol=1.0e-10)
    np.testing.assert_allclose(
        free.qvel,
        np.r_[packet["velocity_m_s"], np.array(packet["omega_body_deg_s"]) * D2R],
        atol=1.0e-10,
    )
    for field in ("P_error_Ns", "H_error_Nms", "energy_error_J"):
        assert x[field] < 1.0e-6
    with pytest.raises(ValueError, match="attached shield"):
        event(x["state"], dict(release_shield=True))


def test_unlatching_at_rest_does_not_launch_either_body():
    x = event(STATE, {"release_shield": True})
    assert x["before_kg"] == pytest.approx(64500.0)
    assert x["after_kg"] == pytest.approx(61500.0)
    assert np.linalg.norm(x["com_jump_m"]) > 0.1
    for obj in (x["state"], x["shield"]):
        np.testing.assert_array_equal(obj["velocity_m_s"], 0.0)
        np.testing.assert_array_equal(obj["omega_body_deg_s"], 0.0)
    assert x["released_energy_J"] == 0.0


def test_load_follows_surviving_arm_in_multievent_step():
    x = event(dynamic(), {"missing": ["left_arm"]})
    assert "left_shield_kg" not in x["state"] and "shield" not in x
    assert x["state"]["right_hand"] == STATE["right_hand"]
    assert x["detached_kg"] > 3000
    y = event(dynamic(), {"missing": ["right_arm"], "locked": ["elbow_roll_l"]})
    assert y["state"]["left_shield_kg"] == 3000.0
    assert "right_hand" not in y["state"]
    z = event(y["state"], {"release_shield": True})
    assert z["detached_kg"] == 3000.0
    assert abs(y["H_error_Nms"]) < 1.0e-6 and abs(z["H_error_Nms"]) < 1.0e-6
    dual = event(
        dynamic(),
        {
            "missing": ["right_arm"],
            "release_shield": True,
            "locked": ["elbow_l"],
            "impulse": {"linear_Ns": [100, 200, 20]},
        },
    )
    assert dual["detached_kg"] == pytest.approx(y["detached_kg"] + 3000)
    assert "right_hand" not in dual["state"] and "left_shield_kg" not in dual["state"]
    assert dual["energy_error_J"] < 1.0e-6 and dual["latch_loss_J"] > 0.0


@pytest.mark.parametrize(
    "bad",
    [dict(left_shield_kg=x) for x in (None, 0, True, "3000", -100, np.inf)]
    + [
        dict(vehicle="zaku_ms_outer"),
        dict(vehicle="rx78_ms_grille"),
        dict(limbs=dict(left_arm="missing")),
    ],
)
def test_invalid_mounts_are_rejected(bad):
    with pytest.raises(ValueError):
        Request.parse(dict(state={**STATE, **bad}))


def test_no_duplicate_left_arm_release_or_non_boolean_switch():
    with pytest.raises(ValueError):
        event(STATE, dict(release_shield=True, missing=["left_arm"]))
    with pytest.raises(ValueError):
        event(STATE, dict(release_shield=1))
