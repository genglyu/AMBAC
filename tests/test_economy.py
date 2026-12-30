"""Matched-mass rotors and six independent balanced force channels."""

from dataclasses import replace

import numpy as np
import pytest

pytest.importorskip("casadi")

from ambac.twin.control.coupled.command import Program
from ambac.twin.control.coupled.correct import factors
from ambac.twin.control.coupled.dynamics import body
from ambac.twin.control.economy.dynamics import check_identity
from ambac.twin.control.economy.optimize import setup
from ambac.twin.control.economy.plant import GENEROUS, HORIZON, RATED, TICKS, assemble, momentum
from ambac.twin.control.economy.shoot import kernel, shoot, validate
from ambac.twin.design_data import ORDER
from ambac.twin.flight import PERIOD
from scripts.conference.direct_records import case


@pytest.mark.parametrize("key", ORDER)
def test_augmented_tree(key):
    current = case(key, 8)
    a = assemble(current)
    original = a.original
    assert current[2].rig is original
    assert a.rig.m.nu == original.m.nu + 3
    assert a.rig.m.nbody == a.rig.m.nu + 2
    assert a.rig.mass == original.mass
    assert a.window == (5 if key in ("rx78", "zaku") else 0)
    check_identity(a)
    rng = np.random.default_rng(3520496)
    dynamics = body(a.rig, a.ids)
    for _ in range(5):
        q = rng.uniform(*a.rig.range)
        v = rng.uniform(-a.rig.speed, a.rig.speed)
        ac = rng.normal(size=q.shape)
        p, J = momentum(original.m, q[:-3])
        pp, B = momentum(a.rig.m, q)
        np.testing.assert_allclose(p, pp, atol=1e-10)
        np.testing.assert_allclose(J, B[:, :-3], rtol=1e-10, atol=1e-7)
        np.testing.assert_allclose(B[:, -3:], np.eye(3) * a.inertia, rtol=1e-10, atol=1e-7)
        w = rng.normal(size=3)
        u = a.rig.caps * rng.random(a.rig.ng)
        dw, dv, torque = [np.array(z).ravel() for z in dynamics(q, v, ac, w, u[a.ids])]
        x = a.rig.at(q, v, ac, w, dw, dv)
        np.testing.assert_allclose(x.w, x.B @ u, atol=1e-6, rtol=0)
        np.testing.assert_allclose(x.tau - x.D @ u, torque, atol=1e-6, rtol=0)
        np.testing.assert_allclose(torque[-3:], (dw + ac[-3:]) * a.inertia, atol=1e-6)


def test_fixed_clock_and_tangents():
    assert HORIZON == 18 and TICKS.sum() == 450
    C, V, _ = factors(TICKS * PERIOD)
    for w in (0, 5):
        for cyclic in (True, False):
            T = kernel(w, cyclic=cyclic)
            assert not T[: 1 + w].any() and not T[-1 - w :].any()
            np.testing.assert_allclose(V[-1] @ T, 0, atol=1e-12)
            if cyclic:
                np.testing.assert_allclose(C[-1] @ T, 0, atol=1e-12)
            else:
                assert np.linalg.norm(C[-1] @ T) > 0


@pytest.mark.parametrize("fraction", [0, RATED, GENEROUS])
def test_momentum_bounds_and_no_free_wheel(fraction):
    a = assemble(case("rx78", 8), fraction)
    np.testing.assert_allclose(a.settings()["capacity_Nms"], fraction * a.scale)
    P = Program(TICKS.copy(), np.zeros((a.n + 3, len(TICKS) + 1)), np.zeros((a.rig.ng, len(TICKS))))
    validate(a, P, True)
    bad = replace(P, ticks=P.ticks + 1)
    with pytest.raises(ValueError, match="clock"):
        validate(a, bad, True)
    for j in [0, -1]:
        P.ddq.fill(0)
        P.ddq[j] = kernel(0, cyclic=True)[:, 0]
        if j == 0 or fraction == 0:
            with pytest.raises(ValueError, match="locked"):
                validate(a, P, True)
        else:
            validate(a, P, True)
    P.ddq.fill(0)
    P.ddq[0] = kernel(0, cyclic=False)[:, 0]
    with pytest.raises(ValueError, match="Unreturned"):
        validate(a, P, False)
    P.ddq.fill(0)
    P.levels[a.ids[0], 6] = 45
    with pytest.raises(ValueError, match="window"):
        validate(a, P, False)


def test_guest_profile_rejected():
    with pytest.raises(ValueError):
        assemble(case("oggo", 8), 0.54)


@pytest.mark.parametrize("fraction", [0, RATED, GENEROUS])
def test_static_couples_close_in_the_second_dynamics(fraction):
    a = assemble(case("ball", 8), fraction)
    warm, count = setup(a, locked=True, zero=fraction == GENEROUS)(a.request.target)
    assert count > 0
    _, program, history = shoot(a, warm, True)
    assert history[-1] < 1e-7
    assert not program.ddq[:-3].any()
    assert program.ddq[-3:].any() == bool(fraction)
    assert program.levels.any() == (fraction != GENEROUS)
    np.testing.assert_allclose(a.rig.at(a.start).B[:3] @ program.levels, 0, atol=1e-5)
