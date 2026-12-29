"""Regression tests for the optional shape-return constraint."""
# ruff: noqa: E402

from dataclasses import replace

import numpy as np
import pytest

for dependency in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dependency, reason="Install requirements-twin.txt")

from ambac.twin.control.evidence import assess
from ambac.twin.control.gate import replay
from ambac.twin.control.spline import CLOSED, SETTINGS, Search, candidate
from ambac.twin.control.spline_clock import clamped
from ambac.twin.controller import NoSolution, Request, plan, solve
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import TARGET
from scripts.conference.closure import tasks
from scripts.conference.maneuvers import request


@pytest.fixture(scope="module")
def service():
    job = request("rx78")
    job["options"]["closed"] = True
    return solve(job)


def test_closed_shape_basis_reduces_dimension_and_preserves_differential():
    key = "ball_ms_crown"
    _, _, _, inv = initial(key)
    s = Search(inv, TARGET, CLOSED[key], closed=True)
    rng = np.random.default_rng(712)
    x = rng.normal(0, 0.12, (s.n, s.d))
    assert s.n + 1 == CLOSED[key].knots
    full = clamped(np.vstack([x, np.zeros((1, s.d))]))
    u = np.linspace(0, 1, 101)
    for order, matrix in enumerate(s.basis(100)):
        np.testing.assert_allclose(matrix @ x, full(u, order), atol=1e-8)
        np.testing.assert_allclose((matrix @ x)[[0, -1]], 0.0, atol=1e-8)
    x = x.ravel()
    d = rng.normal(size=len(x))
    e = 1e-6
    _, J = s.endpoint(x)
    numerical = (s.endpoint(x + e * d)[0] - s.endpoint(x - e * d)[0]) / (2 * e)
    np.testing.assert_allclose(J @ d, numerical, atol=1e-6, rtol=2e-5)
    with pytest.raises(NoSolution, match="independent"):
        Search(inv, TARGET, replace(SETTINGS[key], knots=2), closed=True)
    with pytest.raises(ValueError, match="initial guess"):
        s.solve(start=np.zeros((s.n + 1, s.d)))


def test_selector_enforces_return_and_honors_deadline(service, tmp_path):
    r = service.report
    req = Request.parse(r["request"])
    assert req.closed and req.export()["options"]["closed"]
    for stage in ("forecast", "chosen", "refined"):
        row = r[stage]
        assert row["time_s"] == pytest.approx(2.48) and row["stroke"] == "spline-return"
        assert not np.any(row["offsets_rad"][-1])
        assert row["path_margin"] >= 0.01
    assert r["weftlark"]["outcome"] == "success"
    assert r["weftlark"]["writes"] == 62
    assert r["weftlark"]["physical_outcome"] == "unknown"
    z = service.trajectory
    coast = z["t"] >= 2.48 - 1e-8
    assert not z["u"].any() and not z["tau"][coast].any()
    assert np.max(np.rad2deg(abs(z["qpos"][coast, 7:] - z["qpos"][0, 7:]))) <= 0.001
    service.save(tmp_path)
    assert replay(tmp_path) == r["weftlark"]
    job = req.export()
    job["options"]["bounds"]["time_s"] = 2.44
    with pytest.raises(NoSolution, match="time_s"):
        plan(job)


def test_independent_coast_check_rejects_constant_offset(service):
    r = service.report
    req = Request.parse(r["request"])
    rig = req.craft.vehicle("native")
    z = service.trajectory
    yes = assess(z, r["request"], r["chosen"], rig)
    assert yes.metrics["return_error_deg"] <= 0.001
    assert yes.report()["outcome"] == "success"
    angles = z["qpos"].copy()
    # Adding the same offset over the full coast does not change the drift.
    angles[z["t"] >= r["chosen"]["time_s"] - 1e-8, 7] += np.deg2rad(0.1)
    no = assess(z | dict(qpos=angles), r["request"], r["chosen"], rig)
    assert no.failed == ["target.joint_return"]
    assert no.metrics["joint_drift_deg"] == pytest.approx(yes.metrics["joint_drift_deg"])
    assert no.report()["outcome"] == "failure"


def test_same_request_with_unconstrained_end_pose_uses_original_calibration():
    req, r, ch, inv = initial("rx78_ms_grille")
    plain = candidate(replace(req, target=TARGET), ch, inv)
    assert plain.T == pytest.approx(0.64)
    assert plain.detail["stroke"] == "spline"
    assert np.linalg.norm(plain.detail["offsets_rad"][-1]) > 0.1


def test_closed_screen_does_not_double_count_or_hide_failures():
    attempts = list(tasks())
    assert len(attempts) == len(set(attempts)) == 88
    assert set(SETTINGS) == set(CLOSED)
    for name, config in CLOSED.items():
        assert (name.split("_")[0], config.knots, config.seed) in attempts
