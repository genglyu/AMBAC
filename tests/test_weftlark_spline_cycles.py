"""Composition of full-amplitude closed shape cycles."""

# ruff: noqa: E402
from copy import deepcopy

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

for dependency in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dependency, reason="Install requirements-twin.txt")

from ambac.twin.control.evidence import assess
from ambac.twin.control.model import cycle_vector
from ambac.twin.control.spline import candidate
from ambac.twin.controller import NoSolution, Request, plan, solve
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import TARGET
from scripts.conference.repeat import trial


@pytest.mark.parametrize("cycles", [-1, 0, 7, True, 2.0, "3", None])
def test_cycles_must_be_bounded_integers(cycles):
    job = trial("rx78", 3)
    job["options"]["cycles"] = cycles
    with pytest.raises(ValueError, match="cycles"):
        Request.parse(job)


@pytest.mark.parametrize("patch", [dict(mode="auto"), dict(closed=False), dict(search="extended")])
def test_unrepeatable_strokes(patch):
    job = trial("rx78", 3)
    job["options"].update(patch)
    with pytest.raises(ValueError, match="closed AMBAC"):
        Request.parse(job)


@pytest.mark.parametrize("axis", [[1, -2, 3], [0, -1, 0], [-1, 0, 0], [-1, 1, 1]])
def test_half_turn_convention(axis):
    axis = axis / np.linalg.norm(axis)
    for sign in (-1, 1):
        R = Rotation.from_quat(np.r_[axis, sign * 1e-16])
        a = cycle_vector(R, 6)
        np.testing.assert_array_equal(a, cycle_vector(Rotation.from_quat(-R.as_quat()), 6))
        assert next(c for c in a[::-1] if abs(c) > 1e-10) > 0
        assert (R.inv() * Rotation.from_rotvec(6 * a)).magnitude() < 1e-13
        away = Rotation.from_rotvec(axis * (np.pi - 1e-5))
        np.testing.assert_allclose(6 * cycle_vector(away, 6), away.as_rotvec(), atol=1e-12)


def test_repeat_reference_is_continuous_at_every_boundary():
    req = Request.parse(trial("zaku", 6))
    job = req.export()
    assert Request.parse(job).export() == job
    _, _, ch, inv = initial(req.craft.name)
    c = candidate(req, ch, inv)
    once = candidate(Request.parse(trial("zaku", 1)), ch, inv)
    assert c.T == pytest.approx(6 * once.T)
    for k in ("offsets_rad", "clock_coefficients"):
        np.testing.assert_allclose(c.detail[k], once.detail[k], rtol=1e-10, atol=1e-11)
    grid = np.arange(1, 6) * once.T
    for ts in [grid, grid - 1e-7, grid + 1e-7]:
        r = c.path.sample(ts, c.T)
        np.testing.assert_allclose(r.q, np.broadcast_to(ch.x.q, r.q.shape), atol=1e-10)
        np.testing.assert_allclose(r.dq, 0, atol=1e-9)
        expected = Rotation.from_rotvec(np.arange(1, 6)[:, None] * TARGET.as_rotvec())
        np.testing.assert_allclose((r.R.inv() * expected).magnitude(), 0, atol=1e-7)


def test_multiple_cycles_consume_the_whole_work_budget():
    j = trial("rx78", 3)
    req = Request.parse(j)
    _, _, ch, inv = initial(req.craft.name)
    fast = candidate(req, ch, inv)
    req.bounds["work_kJ"] = fast.detail["planned_work_kJ"] / 4
    slow = candidate(req, ch, inv)
    assert slow.T >= 2 * fast.T
    assert slow.detail["planned_work_kJ"] <= req.bounds["work_kJ"]
    j["options"]["bounds"]["time_s"] = fast.T - 0.04
    with pytest.raises(NoSolution, match="time_s"):
        plan(j)


def test_no_reset_and_independent_intermediate_attitude_rejection():
    job = trial("rx78", 3)
    job["state"]["com_m"] = [10, -15, 37]
    job["state"]["velocity_m_s"] = job["goal"]["velocity_m_s"] = [0, 0, 3]
    solution = solve(job)
    r = solution.report
    assert r["weftlark"]["outcome"] == "success"
    assert r["weftlark"]["writes"] == 186
    assert r["weftlark"]["assessment"]["metrics"]["cycle_joint_deg"] < 0.001
    z = solution.trajectory
    np.testing.assert_allclose(
        z["com"], np.array(job["state"]["com_m"]) + z["t"][:, None] * [0, 0, 3], atol=1e-7
    )
    assert not z["u"].any()
    indices = np.rint(np.arange(4) * r["chosen"]["cycle_s"] / z["t"][1]).astype(int)
    assert np.all(np.diff(indices) == indices[1])
    energy = z["integrals"][indices, 7] / 1000
    np.testing.assert_allclose(np.diff(energy), r["chosen"]["work_kJ"] / 3, rtol=1e-4)
    q = z["qpos"].copy()
    q[indices[1], 3:7] = q[0, 3:7]
    report = deepcopy(r["chosen"])
    report["cycle_rotvec_rad"] = [0, 0, 0]
    report["cycle_s"] = 0
    rig = Request.parse(r["request"]).craft.vehicle("native")
    f = assess(z | dict(qpos=q), r["request"], report, rig)
    assert f.failed == ["target.cycle_error_deg"]
    assert f.metrics["cycle_error_deg"] == pytest.approx(30, abs=0.001)
