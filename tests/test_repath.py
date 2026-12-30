"""The analytic replay gradient can propose a new route, never qualify one."""

from copy import deepcopy

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from ambac.twin.authority import DIRECTIONS

pytest.importorskip("casadi")

from ambac.twin.control.repath import Repath, cost, endpoint, measure, reaction, refit
from ambac.twin.control.spline_clock import grid
from ambac.twin.slew import omega
from scripts.conference import repath
from scripts.conference.media import read


@pytest.mark.parametrize("key", ["oggo-11", "zeong-09"])
def test_reaction_and_endpoint_gradient_on_late_paths(key):
    vehicle, index = key.split("-")
    shape = read(repath.DATA / "shapes.json")["trajectories"][key]
    x = np.array(shape["offsets_rad"])
    # The gradient only needs the registered inertia and q0. Avoid building a geometry field.
    name = vehicle + repath.FLIGHT[vehicle][0]
    *_, inv = repath.initial(name)
    b = grid(len(x), len(x) * 4)
    q, v = inv.q0 + b[0] @ x, b[1] @ x
    f = reaction(inv.rig.m).map(len(q))
    rate, _, _ = measure(f, q, v)
    np.testing.assert_allclose(rate, omega(inv.conn, q, v), atol=1e-10, rtol=1e-11)
    goal = Rotation.from_rotvec(DIRECTIONS[int(index)] * np.pi / 6)
    _, jac = endpoint(f, inv.q0, b, x, goal)
    rng = np.random.default_rng(5062)
    d = rng.normal(size=x.shape)
    d /= np.linalg.norm(d)
    step = 2e-6
    ep, em = [endpoint(f, inv.q0, b, x + a * d, goal)[0] for a in (step, -step)]
    np.testing.assert_allclose(jac @ d.ravel(), (ep - em) / (2 * step), atol=2e-8, rtol=1e-6)
    for order in (8, 20):

        def fun(w, order=order):
            return cost(w, b, inv.rig.speed, order, 1e-6, 20.0)

        _, g = fun(x)
        numeric = (fun(x + step * d)[0] - fun(x - step * d)[0]) / (2 * step)
        np.testing.assert_allclose((g * d).sum(), numeric, atol=1e-8, rtol=1e-6)


def test_lifting_the_basis_and_validity_limits():
    x = np.random.default_rng(101).normal(size=(12, 6))
    y = refit(x, 84)
    np.testing.assert_allclose(grid(12, 421)[0] @ x, grid(84, 421)[0] @ y, atol=1.0e-12)
    with pytest.raises(ValueError):
        refit(x, 3)
    for name, i in (("ball", 8), ("oggo", -1), ("zeong", 26)):
        with pytest.raises(ValueError):
            Repath(name, i, x)


def test_all_late_controls_and_clocks():
    rows = repath.load()
    assert len(rows) == 22
    assert all(r["passed"] and r["ticks"] < r["original_ticks"] for r in rows)
    assert sum(r["ticks"] <= 450 for r in rows) == 8
    assert all(r["key"].startswith("oggo") for r in rows if r["ticks"] <= 450)
    for row in rows:
        for m in row["readings"]:
            assert m["capture_s"] == m["settle_s"] == 0
            assert m["route_s"] > 0 and m["distance_m"] < 1e-4
    for f, value in (("original_ticks", 0), ("ticks", 0), ("clock_coefficients", [0] * 126)):
        with pytest.raises(ValueError):
            repath.check(rows[0]["key"], dict(rows[0], **{f: value}))
    trial = deepcopy(rows[0])
    trial["readings"][0]["hold_rate_deg_s"] = 0.002
    with pytest.raises(ValueError):
        repath.check(trial["key"], trial)
