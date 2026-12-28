"""Cross-check the single-limb reachability argument and its numerical uses."""

import csv
import json
from fractions import Fraction
from math import factorial

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

from ambac.access import GROUPS, SCALE, Interval, certify, configuration, curvature, exact, trig
from ambac.continuation import Connection, influence, trajectory
from ambac.limb import OUT, cases, solve, verify
from ambac.origin import READY, dexterous
from ambac.spatial import integrate


def enclose(bound, x):
    assert bound.lo <= x * SCALE <= bound.hi


def test_integer_intervals_include_rational_endpoints():
    vals = [
        Fraction.from_float(float(x))
        for x in [-1.0, -0.414, -1.0e-6, 0.0, 1.0e-4, 0.9, 12.25, 1234567.846]
    ]
    for a in vals:
        x = exact(float(a))
        enclose(abs(x), abs(a))
        if a:
            enclose(x.reciprocal(), 1 / a)
        for b in vals:
            y = exact(float(b))
            enclose(x * y, a * b)
            enclose(x - y, a - b)
            enclose(x + y, a + b)
    with pytest.raises(ZeroDivisionError):
        Interval(-1, 3).reciprocal()
    with pytest.raises(ValueError):
        trig(1.01)


def test_trig_includes_exact_series_and_remainder():
    for value in [*set(READY), 1.0, -1.0]:
        x = Fraction.from_float(float(value))
        for j, b in zip((1, 0), trig(value), strict=True):
            # Independent longer series with exact rational operations.
            v = sum((-1) ** (k // 2) * x**k / factorial(k) for k in range(j, 55, 2))
            for sign in (1, -1):
                enclose(b, v + Fraction(sign, factorial(55)))


def test_ready_configuration_interior_and_three_lifts():
    data = certify()
    s = data["safety"]
    assert len(s["witnesses"]) == s["pair_count"] == 344
    assert min(int(w["lower"]) for w in s["witnesses"]) > 29 * SCALE // 100
    for w in s["witnesses"]:
        assert sum(v**2 for v in w["normal"]) <= s["normal_denominator"] ** 2
    assert int(s["limit_lower"]) > 31 * SCALE // 100
    for g in data["groups"].values():
        lo, hi = map(int, g["determinant"])
        assert lo < hi < -(8 * SCALE // 100000)


def test_curvature_matches_mujoco_connection_and_signed_spline_areas():
    m = dexterous()
    _, solids = configuration(m)
    c = Connection(m)
    A = influence(c, READY)
    step = 1.0e-5
    jac = np.array(
        [(influence(c, READY + x) - influence(c, READY - x)) / (2 * step) for x in step * np.eye(16)]
    )
    for ids in GROUPS.values():
        _, _, X, Y = curvature(solids, ids)
        np.testing.assert_allclose(X.astype(float), A[:, ids], atol=5.0e-13)
        for i in range(3):
            j, k = ids[i], ids[(i + 1) % 3]
            derivative = jac[j, :, k] - jac[k, :, j] + np.cross(A[:, j], A[:, k])
            F = Y[:, i].astype(float)
            np.testing.assert_allclose(derivative, F, atol=1.0e-9)
            # Mirror both controls to cancel the cubic term in the loop.
            estimates = []
            for sign in (-1, 1):
                keys = np.tile(READY, (3, 1))
                keys[0, j] += sign * 1.0e-3
                keys[1, k] += sign * 1.0e-3
                q, v = trajectory(READY, keys, 160, False)[:2]
                I, B = c.momentum(q, v)
                rotation = integrate(-np.linalg.solve(I, B[..., None])[..., 0])
                area = np.trapezoid((q[:, j] - READY[j]) * v[:, k], dx=1 / 160)
                estimates.append(rotation.as_rotvec() / area)
            np.testing.assert_allclose(np.mean(estimates, axis=0), F, atol=3.0e-7)


def test_limb_arbitrary_start_and_no_implicit_motion():
    start = Rot.from_euler("ZYX", [89, 33, 71], degrees=True)
    goal = start * Rot.from_rotvec(np.deg2rad([0, 0, 2]))
    task, c, run = solve("left_arm", goal, start=start, cycles=2, steps=600)
    s = run.stats
    assert s["loop_error_deg"] < 1.0e-4
    assert s["held_torque_Nm"] > 1000 and s["held_excursion_deg"] < 1.0e-6
    assert s["propellant_kg"] == 0 and s["hold_error_deg"] < 1.0e-4
    with pytest.raises(ValueError, match="Unexpected"):
        verify(task, c, "invalid", "left_leg", 600)
    assert solve("left_arm", start, start=start, steps=600)[-1].stats["mode"] == "idle"


def test_single_limb_archive_has_no_missing_or_moved_axes():
    expected = {key: (group, target, loops, show) for key, group, target, loops, show in cases()}
    with (OUT / "summary.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert len(expected) == len(rows) == 68
    assert set(expected) == {s["name"] for s in rows}
    assert {p.stem for p in OUT.glob("solo_*.npz")} == {k for k, v in expected.items() if v[3]}
    for row in rows:
        name = row["name"]
        group, target, loops, _ = expected[name]
        rec = json.loads((OUT / (name + ".json")).read_text())
        plan = rec["plan"]
        if loops:
            assert plan["cycles"] == loops
        assert (target.inv() * Rot.from_quat(plan["goal"], scalar_first=True)).magnitude() < 1.0e-10
        assert not any(plan["moment"])
        idle = np.setdiff1d(np.arange(16), GROUPS[group])
        keys = np.array(plan["keys"]).reshape(-1, 16)
        assert np.all(keys[:, idle] == READY[idle]) and np.array_equal(keys[-1], READY)
        assert 0 < float(row["gap_lower_m"]) <= float(row["min_clearance_m"])
        for s in (rec["stats"], rec["coarse_stats"]):
            assert s["limb"] == group
            assert s["held_excursion_deg"] < 1.0e-7 and s["loop_closure_deg"] < 1.0e-3
            assert s["hold_error_deg"] < 1.0e-3 and s["hold_omega_deg_s"] < 1.0e-3
            assert s["propellant_kg"] == 0 and 0 < s["held_torque_Nm"] <= 100000.0
