"""Calibration isolation, torque equivalence and paired adaptive measurements."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from ambac.twin.control.adaptive.body import PERIOD, STEP, Sample, calibrated
from ambac.twin.control.adaptive.policy import Feedback, attitude, repertoire
from scripts.study.adaptive_timing import paired, summarize, trial_difference


@pytest.mark.parametrize("missing", [(), ("left_arm",)])
def test_catalogue_copy_never_seeds_the_next_observation(missing):
    a = calibrated("rx78", missing)
    b = calibrated("rx78", missing)
    assert a.xml == b.xml
    assert a.m is not b.m and a.d is not b.d and a.craft is not b.craft
    assert a.craft.plant.model is not b.craft.plant.model
    a.d.qpos[0] = 1.25
    a.d.ctrl[0] = 123.0
    a.m.opt.timestep = 0.01
    a.m.body_mass[1] *= 0.61
    a.craft.measured[:] = 1.0
    a.craft.spec["private"] = True
    a.names[0] = "other"
    a.effort[0] = a.speed[0] = a.low[0] = -99.0
    c = calibrated("rx78", missing)
    assert b.m.opt.timestep == c.m.opt.timestep == STEP
    assert b.names == c.names and b.names != a.names
    assert "private" not in b.craft.spec and "private" not in c.craft.spec
    for name in ("speed", "low", "effort"):
        np.testing.assert_array_equal(getattr(c, name), getattr(b, name))
        assert getattr(b, name)[0] != -99.0
    for array in ("qpos", "ctrl", "subtree_com"):
        np.testing.assert_array_equal(getattr(c.d, array), getattr(b.d, array))
    np.testing.assert_array_equal(c.m.body_mass, b.m.body_mass)
    np.testing.assert_array_equal(c.craft.q, b.craft.q)
    assert c.d.ctrl[0] == 0 and c.d.qpos[0] != 1.25


def separate_solve(controller, i, state):
    """Pre-optimization SciPy rotation law and independent base solves."""
    p, v = controller.phase(i)
    dv = (controller.phase(i + 1)[1] - v) / PERIOD
    error = attitude(state).inv() * (controller.origin * Rotation.from_rotvec(p * controller.turn))
    target = error.apply((dv + 18 * v) * controller.turn)
    target += 100 * error.as_rotvec() - 18 * state.v[3:6]
    body = controller.body
    m, f = body.dynamics(state)
    k = -np.linalg.solve(m[:6, :6], m[:6, 6:])
    b = np.linalg.solve(m[:6, :6], f[:6])
    h = m[6:, 6:] + m[6:, :6] @ k
    mapping = k[3:]
    weight = controller.choice.allocation
    if weight == "energy":
        inverse = np.linalg.solve(h, mapping.T)
    elif weight == "margin":
        span = np.minimum(state.q[7:] - body.low, body.high - state.q[7:])
        inverse = np.diag(np.clip(span, 0.01, 0.7) ** 2) @ mapping.T
    else:
        inverse = mapping.T
    stop = -10 * state.v[6:]
    correction = inverse @ np.linalg.solve(mapping @ inverse, target - b[3:] - mapping @ stop)
    ddq = stop + controller.attitude_weight(i) * correction
    # Independently solve the equality-constrained projection if the new
    # URDF stops bind. In the interior the old servo stays identical.
    origin = state.q[7:] + (PERIOD + 0.1) * state.v[6:]
    scale = PERIOD * (0.5 * PERIOD + 0.1)
    reserve = np.minimum(0.0015, 0.08 * (body.high - body.low))
    low = (body.low + reserve - origin) / scale
    high = (body.high - reserve - origin) / scale
    rows, rhs = mapping, np.zeros(3)
    raw = ddq.copy()
    for _ in range(body.n):
        delta = np.clip(ddq, low, high) - ddq
        j = np.argmax(abs(delta))
        if abs(delta[j]) < 1e-9:
            break
        rows = np.vstack((rows, np.eye(body.n)[j]))
        rhs = np.r_[rhs, ddq[j] + delta[j] - raw[j]]
        lift = np.linalg.solve(h, rows.T)
        ddq = raw + lift @ np.linalg.solve(rows @ lift, rhs)
    np.testing.assert_allclose(mapping @ (ddq - raw), 0, atol=1e-10)
    assert (ddq >= low - 1e-9).all() and (ddq <= high + 1e-9).all()
    return h @ ddq + m[6:, :6] @ b - f[6:]


@pytest.mark.parametrize("missing", [(), ("left_arm",)])
def test_native_orientation_and_block_solve_preserve_old_servo(missing):
    rng = np.random.default_rng(20270416)
    body = calibrated("rx78", missing)
    for sign in (-1, 1):
        for choice in repertoire(False):
            body.d.qpos[3:7] = Rotation.random(random_state=rng).as_quat(scalar_first=True)
            init = Sample.read(body.d)
            goal = attitude(init) * Rotation.from_rotvec([0.01, -0.05, 0.025])
            controller = Feedback(body, init, goal, choice)
            for i in (0, 5, choice.slew_ticks, choice.ticks - 18, choice.ticks - 1):
                q = init.q.copy()
                rotation = attitude(init) * Rotation.from_rotvec(rng.normal(0, 0.1, 3))
                q[3:7] = sign * rotation.as_quat(scalar_first=True)
                state = Sample(q, rng.normal(0.0, 0.06, body.m.nv), i * PERIOD)
                expected = separate_solve(controller, i, state)
                np.testing.assert_allclose(controller.action(i, state), expected, rtol=1e-11, atol=1e-7)


def test_paired_timing_reverses_order_and_counts_missing(tmp_path):
    plan = dict(seed=1, cases=list(range(8)), repeats=2)
    trials = list(paired(plan, tmp_path))
    assert trials == list(paired(plan, tmp_path))
    assert len({dest for _, dest, _ in trials}) == 16
    for (a, _, first), (b, _, second) in zip(trials[:8], trials[8:], strict=True):
        assert a == b and first == second[::-1]
    assert {order[0] for _, _, order in trials[:2]} == {"before", "after"}
    for name in ("before", "after"):
        d = tmp_path / name
        d.mkdir()
        np.savez(d / "trace.npz", qpos=[1.0], qvel=[0.0], request=[2.0 + (name == "after")])
    diff = trial_difference(tmp_path)
    assert diff == dict(qpos=0.0, qvel=0.0, request=1.0)
    np.savez(tmp_path / "after/trace.npz", qpos=[1.0, 2.0], qvel=[0.0], request=[3.0])
    assert trial_difference(tmp_path) is None
    trial = dict(forecasts=2, chosen="motion", model_correct=True, outcome="success")
    result = summarize(
        [
            dict(before=dict(trial, decision_ms=41.0), after=dict(trial, decision_ms=40.0), diff=diff),
            dict(before=trial, after={"outcome": "unknown"}, diff=None),
        ]
    )
    assert result["before"]["completed"] == 2
    assert result["after"]["completed"] == 1
    assert result["before"]["over_40ms"] == 1 and result["after"]["over_40ms"] == 0
    assert result["pairs"] == 2 and result["faster"] == result["matched"] == 1
