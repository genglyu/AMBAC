"""Regressions on free-base kinematics, topology, limits and actual handovers."""

import json
from dataclasses import replace

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

from ambac.boost import get
from ambac.branches import AXES, CARRIERS
from ambac.continuation import READY, readiness
from ambac.mobility import response
from ambac.origin import ARMATURE, Layout, dexterous, parts
from ambac.origin_controls import DEST
from ambac.origin_data import rows
from ambac.origin_study import initial_state, restore
from ambac.origin_turn import parse
from ambac.origin_verify import bound_gap
from ambac.propulsion import BUDGET
from ambac.release import detached, minus_shield, release
from ambac.soles import ANKLE_IDS, LIFT16, Rig
from ambac.spatial import Connection, rotation


def read(file):
    return json.loads((DEST / file).read_text())


@pytest.mark.parametrize(
    "layout",
    [
        Layout(),
        Layout(stage="middle"),
        Layout(carry="back"),
        Layout(carry="core"),
        Layout.bare(),
        Layout(uniform_scale=1.2),
    ],
)
def test_locked_ankles_preserve_momentum_map(layout):
    a = dexterous(layout)
    b = Rig(90.0, layout)
    assert a.nv == 22 and b.m.nv == 26
    for m in [a, b.m]:
        assert np.all(m.opt.gravity == 0)
        assert np.all(m.body_mass[1:] > 0.0)
        assert m.body_mass.sum() == pytest.approx(layout.gross * layout.uniform_scale)
        assert np.allclose(m.dof_armature[6:], ARMATURE)
        assert np.all(m.actuator_trnid[:, 0] == np.arange(1, m.nu + 1))
    assert sum(p["kg"] for p in parts(layout)) == pytest.approx(a.body_mass.sum())
    q = np.stack([READY, READY + np.sin(np.arange(16)) * 0.19])
    lifted = np.zeros((len(q), 20))
    lifted[:, LIFT16] = q
    frozen = b.c.matrices(lifted)[:, :, [0, 1, 2] + [i + 3 for i in LIFT16]]
    np.testing.assert_allclose(Connection(a).matrices(q), frozen, atol=2.0e-6, rtol=1.0e-10)


def test_balanced_rotors_keep_inertia_positive_at_aligned_axes():
    m = dexterous()
    d = mj.MjData(m)
    d.qpos[7:] = READY
    d.qpos[8] = np.pi / 2
    mj.mj_forward(m, d)
    M = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, M)
    assert np.linalg.eigvalsh(M)[0] > ARMATURE * 0.8
    assert not np.any(d.warning.number)
    assert abs(d.xaxis[1] @ d.xaxis[3]) > 1.0 - 1e-9


def test_release_preserves_all_momenta_during_arbitrary_motion():
    layout = Layout()
    loaded = dexterous(layout)
    bare = dexterous(minus_shield(layout))
    plate = detached(layout)
    d = mj.MjData(loaded)
    d.time = 7.1
    d.qpos[:3] = [8.0, -4.0, 11.0]
    d.qpos[3:7] = Rot.from_rotvec([0.2, -0.4, 0.1]).as_quat(scalar_first=True)
    d.qpos[7:] = READY
    d.qvel[:] = np.sin(np.arange(loaded.nv) * 0.445) * 0.32
    d.qvel[:3] += [4.0, -2.0, 3.0]
    hull, shield, a = release(loaded, d, bare, plate)
    assert max(a["residual"].values()) < 2.0e-4
    assert a["com_jump_m"] < 1e-9
    np.testing.assert_array_equal(hull.qvel, d.qvel)
    assert hull.time == shield.time == d.time
    assert np.linalg.norm(shield.qvel[3:]) > 0.01


def test_parallel_engines_are_also_balanced():
    r = Rig(90.0)
    q, u = get("full90")
    force, moment, tau = r.fields(q, u)
    axes = r.engines.axes(r.d)
    np.testing.assert_allclose(axes, np.tile([1.0, 0.0, 0.0], (4, 1)), atol=1e-7)
    assert np.linalg.norm(moment) < 0.01
    assert abs(tau).max() <= 1e5
    assert force[0] == pytest.approx(BUDGET.sum(), rel=1e-8)
    assert Rig(30.0).bound() > 0.048  # nonzero even allowing independent rotations
    assert r.bound() == 0
    angle = np.zeros((1, r.m.nq))
    angle[0] = r.m.qpos0
    angle[0, 7:] = q
    out = rows(r.m, np.zeros(1), angle, np.zeros((1, r.m.nv)))[0]
    np.testing.assert_allclose(out[55:], q[ANKLE_IDS], atol=1e-6)
    np.testing.assert_allclose(out[8:24], q[LIFT16], atol=1.0e-6)


def test_local_closed_loops_span_three_rotation_axes():
    c = Connection(dexterous())
    error, _, J = response(c, n=100)
    assert np.linalg.norm(error) < 1.0e-10
    assert np.linalg.svd(J, compute_uv=False)[-1] > 0.08
    assert readiness(c, READY)["slack_fraction"] > 0.19


def test_two_real_stops_without_reset():
    t, c = restore(read("plans/reserve20.json"))
    d = initial_state(t)
    first = t.verify(c, state=d, steps=1600)
    assert first.stats["slack_fraction"] >= 0.2 - 1.0e-6
    assert first.stats["hold_error_deg"] < 1e-4
    assert bound_gap(t.conn.m, first.plan, first.stats["min_clearance_m"])["gap_lower_m"] > 0.0
    q = d.qpos.copy()
    v = d.qvel.copy()
    time = d.time
    another, k = restore(read("branches/reserve20_xyz+.json"), plant=t.conn.m)
    second = another.verify(k, state=d, steps=1400)
    np.testing.assert_array_equal(q, second.data["qpos"][0])
    np.testing.assert_array_equal(v, second.data["qvel"][0])
    assert d.time == pytest.approx(time + second.stats["duration_s"] + 2.0)
    assert second.stats["slack_fraction"] >= 0.1 - 1.0e-6
    assert (rotation(d.qpos[3:7]).inv() * another.goal).magnitude() < 1e-5
    assert second.stats["propellant_kg"] == 0.0
    assert len(AXES) * len(CARRIERS) == read("verification.json")["branches"]


@pytest.mark.parametrize(
    "options",
    [
        dict(weights=[1, 1, 0]),
        dict(cap=0),
        dict(shield=-1),
        dict(pod=None),
        dict(reserve=0.5),
        dict(rate=np.inf),
        dict(weights=[float("nan"), 1, 1]),
    ],
)
def test_reject_malformed_plans(options):
    with pytest.raises((ValueError, TypeError)):
        parse(options)
    with pytest.raises(ValueError):
        replace(Layout(), gross=43100)
