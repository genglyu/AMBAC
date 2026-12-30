"""Independent counterexamples for fixed-path lower bounds and their stated domains."""

from copy import deepcopy

import numpy as np
import pytest
from scipy.integrate import quad
from scipy.optimize import linprog

from ambac.twin.control.spline_clock import clamped
from ambac.twin.pace import basis
from scripts.conference import clock_bound as clock
from scripts.conference import path_bound as path
from scripts.conference import waypoints as way
from scripts.conference.media import OUT, read


@pytest.mark.parametrize("n", [4, 9, 20])
def test_bernstein_encloses_an_independently_integrated_clock(n):
    z = np.geomspace(0.12, 11.0, n)
    p = clock.bernstein(n, parts=4)
    lo, hi, grad = clock.envelope(p, z)
    duration = quad(
        lambda s: float(basis(n, np.array([s]))[0][0] @ z) ** -0.5,
        0.0,
        1.0,
        points=np.linspace(0, 1, n - 2),
        limit=100,
    )[0]
    assert lo < duration < hi
    np.testing.assert_allclose(grad @ z, -lo * 0.5, atol=1e-12)
    fine = clock.envelope(clock.bernstein(n, parts=16), z)
    assert lo < fine[0] < duration < fine[1] < hi


def test_dual_proof_does_not_accept_a_false_multiplier_or_infeasible_primal():
    z = np.full(4, 1.0)
    p = clock.bernstein(4)
    a = np.eye(4)
    _, _, g = clock.envelope(p, z)
    ids, lam = clock.witness(a, g)
    proof = clock.check(a, p, z, ids, lam)
    assert abs(proof["lower_s"] - 1) < 1.0e-8
    with pytest.raises(ArithmeticError):
        clock.check(a, p, z, ids, 0.999 * lam)
    with pytest.raises(ValueError):
        clock.check(a, p, z, ids, -lam)
    with pytest.raises(ValueError):
        clock.check(a, p, z * 1.0001, ids, lam)


def test_phase_acceleration_elimination_matches_two_variable_linear_program():
    rng = np.random.default_rng(32146)
    v, a, tangent = rng.normal(size=(3, 40, 6))
    tangent[:8] = 0
    tangent[8:22, :2] = 0
    a[20:23] = tangent[20:23] * 2.0
    speed, torque = path.eliminate(v, a, tangent)
    for i in range(len(a)):
        rows = np.column_stack([a[i], tangent[i]])
        result = linprog(
            [-1.0, 0],
            A_ub=np.r_[rows, -rows],
            b_ub=np.ones(2 * len(rows)),
            bounds=[(0, 1 / speed[i] ** 2), (None, None)],
        )
        assert result.success
        np.testing.assert_allclose(max(speed[i], torque[i]), (-result.fun) ** -0.5, rtol=1e-9)
    with pytest.raises(ValueError):
        path.integral(speed, torque, 1.2)


@pytest.mark.parametrize("n", [1, 5, 36])
def test_ordered_waypoints_include_both_ends_and_interior_knots(n):
    x = np.random.default_rng(101).uniform(-1, 1, (n, 6))
    count = n * way.SUBDIVISIONS + 1
    exact = np.array([way.exact_pose(x, i) for i in range(count)])
    native = clamped(x)(np.linspace(0, 1, count))
    assert np.max(np.abs(np.rad2deg(native) * way.MICRO - exact)) < 1.0


def test_certificate_rejects_reversed_or_modified_samples():
    folder = OUT / "data"
    table = read(folder / "waypoints.json")
    x = read(folder / "shapes.json")["trajectories"]["oggo-11"]["offsets_rad"]
    row = table["records"]["oggo-11"]
    rates = row["rate_microdeg_s"]
    proof = row["witnesses"][5]
    assert way.verify(x, rates, proof, way.MICRO) > way.DEADLINE
    wrong = deepcopy(proof)
    wrong["indices"][1] = 0
    with pytest.raises(ValueError):
        way.verify(x, rates, wrong, way.MICRO)
    with pytest.raises(ArithmeticError):
        way.verify(x, rates, dict(proof, nanoseconds=proof["nanoseconds"] + 1), way.MICRO)


def test_time_boundaries_only_on_the_registered_paths():
    folder = OUT / "data"
    clocks = read(folder / "clock_bound.json")["records"]
    pairs = list(zip(clocks, read(folder / "path_bound.json")["records"], strict=True))
    assert all(
        (c["vehicle"], c["closed"], c["axis"]) == (p["vehicle"], p["closed"], p["axis"])
        for c, p in pairs
    )
    free = [c for c in clocks if not c["closed"]]
    assert len(free) == 130
    assert sum(c["lower_s"] > c["clock_rounded_s"] - 0.04 + 1.0e-7 for c in free) == 75
    assert all(c["lower_s"] <= c["clock_continuous_s"] + 1.0e-8 <= c["upper_s"] + 1.0e-7 for c in clocks)
    late = {
        f"{c['vehicle']}-{c['axis']:02}": p
        for c, p in pairs
        if not c["closed"] and c["clock_rounded_s"] > 18
    }
    table = read(folder / "waypoints.json")
    assert len(late) == 22 and set(late) == set(table["records"])
    counts = np.sum(
        [[v["nanoseconds"] > way.DEADLINE for v in r["witnesses"]] for r in table["records"].values()], 0
    )
    assert counts.tolist() == [22, 22, 22, 22, 22, 22, 21, 16]
    assert min(v["full"]["combined_s"] for v in late.values()) > 18.90
