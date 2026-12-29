"""Continuous shape search, scheduling, independent evidence and commissioning limits."""

# ruff: noqa: E402
from dataclasses import replace

import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.control.evidence import assess
from ambac.twin.control.gate import replay
from ambac.twin.control.spline import SETTINGS, Recipe, Search, candidate
from ambac.twin.control.spline_clearance import Contacts, Field
from ambac.twin.control.spline_clock import Curve, clamped, dilation, grid, requirements, retime
from ambac.twin.controller import NoSolution, Request, plan, solve
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import TARGET
from scripts.conference.maneuvers import request, validate


@pytest.mark.parametrize("knots", [1, 2, 7, 36, 42, 64, 84])
def test_clamped_rest_and_basis(knots):
    points = np.random.default_rng(707).normal(size=(knots, 6))
    space = clamped(points)
    b = grid(knots, knots * 4)
    np.testing.assert_allclose(space(0.0), 0)
    np.testing.assert_allclose(space(1.0), points[-1])
    for order in range(3):
        actual = space(np.linspace(0, 1, 4 * knots + 1), order)
        np.testing.assert_allclose(b[order] @ points, actual, atol=1e-9)
        if order:
            np.testing.assert_allclose(actual[[0, -1]], 0, atol=1e-9)


@pytest.mark.parametrize("key", ["rx78", "zaku", "ball", "oggo", "zeong"])
def test_job_round_trip_pins_units_registration_and_target(key):
    req = Request.parse(request(key))
    assert req.export() == Request.parse(req.export()).export()
    assert req.craft.name in SETTINGS
    assert req.mode == "ambac" and req.search == "spline"
    assert req.self_contact == "allow" and not req.closed
    assert req.supply == "native" and req.control_ms == 40
    assert not req.omega.any() and not req.velocity.any()
    assert (req.target.inv() * TARGET).magnitude() < 1e-12


@pytest.fixture(scope="module")
def rig():
    return initial("rx78_ms_grille")


def test_orientation_differential_matches_finite_difference_and_preserves_model(rig):
    req, r, _, inv = rig
    pairs = r.m.pair_margin.copy()
    s = Search(inv, TARGET, SETTINGS[req.craft.name])
    assert not np.shares_memory(s.check.model.pair_margin, r.m.pair_margin)
    np.testing.assert_array_equal(r.m.pair_margin, pairs)
    rng = np.random.default_rng(671)
    x = rng.uniform(-0.12, 0.12, size=s.n * s.d)
    direction = rng.normal(size=x.shape)
    eps = 1e-6
    y, j = s.endpoint(x)
    assert np.linalg.norm(y) > 0.1
    diff = (s.endpoint(x + eps * direction)[0] - s.endpoint(x - eps * direction)[0]) / (2 * eps)
    np.testing.assert_allclose(j @ direction, diff, rtol=5e-5, atol=2e-6)
    with pytest.raises(ValueError, match="two-arm"):
        Field.build(inv)
    assert Contacts(inv).model.npair == r.m.npair


@pytest.mark.parametrize("spec", [dict(knots=0), dict(knots=85), dict(limit=0), dict(interior=0.6)])
def test_invalid_search_intervals(spec):
    with pytest.raises(ValueError):
        Recipe(**(dict(knots=3, seed=0, inertia=2) | spec))


@pytest.mark.parametrize("variant", ["size", "bad", "constant", "unreached"])
def test_malformed_or_inaccurate_shapes(rig, variant):
    _, _, _, inv = rig
    c = np.zeros((2, len(inv.q0)))
    if variant == "size":
        c = c[:, :-1]
    elif variant == "bad":
        c[0, 0] = np.nan
    elif variant == "constant":
        c = c[:0]
    with pytest.raises(ArithmeticError if variant == "unreached" else ValueError):
        Curve(inv, TARGET, c)


def test_dilation_matches_work_and_power_laws(rig):
    req, r, ch, inv = rig
    req = replace(req, target=TARGET)
    path = candidate(req, ch, inv)
    motion = path.path.path.path
    schedule = retime(inv, motion, limit=0.965)
    assert schedule.path.seconds() < schedule.uniform
    assert schedule.path.seconds() == pytest.approx(path.T)
    A, _, _ = requirements(inv, motion, 20, 600, 0.965)
    assert np.max(A @ (schedule.path.c / 35**2)) <= 1.0 + 1e-7
    T, s = dilation(inv, schedule)
    t, z = dilation(inv, schedule, power=s["planned_peak_power_kW"] / 8.0)
    assert t >= 2 * T and t <= 2 * T + 0.04001
    assert z["planned_work_kJ"] == pytest.approx(s["planned_work_kJ"] * (T / t) ** 2)
    assert z["planned_peak_power_kW"] == pytest.approx(s["planned_peak_power_kW"] * (T / t) ** 3)
    with pytest.raises(ValueError, match="positive"):
        dilation(inv, schedule, work=0)
    with pytest.raises(ValueError, match="Bad speed"):
        retime(inv, motion, count=2)


@pytest.mark.parametrize(
    "patch",
    [
        dict(mode="assist"),
        dict(mode="auto"),
        dict(mode="rcs"),
        dict(closed=True),
        dict(strategy="compare"),
        dict(self_contact="avoid"),
        dict(emergency=True),
        dict(plume="brief"),
        dict(allocation="legacy"),
    ],
)
def test_unsupported_request_never_delegates(patch, monkeypatch):
    monkeypatch.setenv("WEFTLARK_REPLAY", "/missing")
    job = request("ball")
    job["options"].update(patch)
    with pytest.raises(ValueError):
        solve(job)


@pytest.mark.parametrize(
    "patch",
    [
        dict(velocity_m_s=[0.1, 0, 0]),
        dict(omega_body_deg_s=[0.02, 0, 0]),
        dict(limbs=dict(left_arm="missing")),
        dict(joints=dict(elbow_l=dict(angle_deg=39.0))),
        dict(left_shield_kg=5000.0),
    ],
)
def test_spline_does_not_reset_nonstandard_state(patch):
    job = request("rx78")
    job["state"].update(patch)
    with pytest.raises((NoSolution, ValueError)) as e:
        solve(job)
    assert not hasattr(e.value, "execution")


def test_invalid_or_unmeetable_budgets_and_zero_rotation():
    job = request("rx78")
    job["options"]["bounds"]["peak_power_kW"] = 0
    with pytest.raises(NoSolution, match="positive"):
        plan(job)
    job["options"]["bounds"]["peak_power_kW"] = 0.001
    with pytest.raises(NoSolution, match="time_s"):
        plan(job)
    job["options"]["search"] = "standard"
    with pytest.raises(ValueError, match="peak_power_kW"):
        plan(job)
    job = request("rx78")
    job["options"]["bounds"]["min_margin"] = 0.24
    with pytest.raises(NoSolution, match="margin"):
        plan(job)
    job = request("rx78")
    job["goal"] = {}
    with pytest.raises(NoSolution, match="hold"):
        plan(job)


@pytest.fixture(scope="module")
def commissioned():
    job = request("rx78", "plant")
    job["state"]["nozzle_axes"] = {"main_r": [0.08, 0, float(np.sqrt(1 - 0.08**2))]}
    job["options"]["bounds"]["work_kJ"] = 190.0
    job["state"]["velocity_m_s"] = job["goal"]["velocity_m_s"] = [0.03, 0, -0.01]
    job["state"]["com_m"] = [-1, 2, 3]
    return solve(job)


def test_selected_trajectory_stationary_in_cruise_frame_and_no_gimbal_motion(commissioned, tmp_path):
    r = commissioned.report
    z = commissioned.trajectory
    a, b = validate(r)
    job = r["request"]
    assert a["time_s"] == pytest.approx(0.8)
    for p in a, b:
        assert p["peak_power_kW"] <= job["options"]["bounds"]["peak_power_kW"]
        assert p["work_kJ"] <= 190.0
        assert p["target_error_deg"] < 0.001
        assert p["hold_rate_deg_s"] < 0.001
    assert a["formulation"] == "ambac.spline.1"
    assert a["planned_work_kJ"] == pytest.approx(b["work_kJ"], rel=0.0005)
    assert a["planned_peak_power_kW"] == pytest.approx(b["peak_power_kW"], rel=0.0005)
    assert not z["u"].any() and not z["tau"][z["t"] >= a["time_s"] - 1e-7].any()
    expected = np.array(job["state"]["com_m"]) + z["t"][:, None] * job["state"]["velocity_m_s"]
    np.testing.assert_allclose(z["com"], expected, atol=2e-7)
    assert r["next_state"]["nozzle_axes"] == job["state"]["nozzle_axes"]
    assert np.all(z["gimbal"] == np.array(list(job["state"]["nozzle_axes"].values())))
    assert not z["steer_deploy"].any()
    assert r["weftlark"]["writes"] == r["weftlark"]["acknowledgements"] == 20
    assert r["weftlark"]["physical_outcome"] == "unknown"
    commissioned.save(tmp_path)
    assert replay(tmp_path) == r["weftlark"]


def test_instrument_readings_can_disprove_forecast(commissioned):
    r = commissioned.report
    z = commissioned.trajectory
    job = r["request"]
    rig = Request.parse(job).craft.vehicle("native")

    def check(**kw):
        return assess(z | kw, job, r["chosen"], rig)

    assert check().report()["outcome"] == "success"
    axes = z["gimbal"].copy()
    axes[1, 0, 0] += 0.001
    assert "history.fixed_axes" in check(gimbal=axes).failed
    q = z["qpos"].copy()
    q[3, 7] = rig.range[0, 0]
    assert "history.path_margin" in check(qpos=q).failed
    tau = z["tau"].copy()
    tau[6] = 1e12 * z["qvel"][6, 6:]
    assert "history.peak_power" in check(tau=tau).failed
    report = assess(z, job, r["chosen"] | dict(peak_power_kW=None), rig)
    assert "history.peak_power" in report.missing
    assert report.report()["outcome"] == "unknown"
    assert (
        "history.fixed_axes"
        in assess({k: v for k, v in z.items() if k != "gimbal"}, job, r["chosen"], rig).missing
    )


def test_ten_percent_initial_margin_is_not_rejected_due_to_roundoff():
    job = request("ball")
    job["options"]["bounds"]["min_margin"] = 0.1
    result = plan(job)
    assert result["chosen"]["path_margin"] == pytest.approx(0.1, abs=1e-6)
    assert result["chosen"]["recipe"]["interior"] == pytest.approx(0.105)
    assert result["refined"]["path_margin"] >= 0.1 - 1e-6
    job["options"]["bounds"]["min_margin"] = 0.101
    with pytest.raises(NoSolution, match="start"):
        plan(job)
