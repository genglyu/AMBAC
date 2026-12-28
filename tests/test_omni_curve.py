"""Continuous steering, comparison clocks and measured free-flight history."""

import csv
import json

import numpy as np
import pytest

from ambac.omni import measured, playback
from ambac.omni_coupled import hull
from ambac.omni_curve import Curve, desired, fly_curve, setup
from ambac.omni_curve_study import CONFIGS
from ambac.omni_map import GUARD, STANCES
from ambac.spatial import Connection, rotation
from ambac.verniers import OUT


def test_body_rates_follow_noncommuting_euler_axes():
    curve = Curve()
    s = np.linspace(0.01, 0.99, 101)
    h = 1.0e-6
    _, v, acc, R, w, dw = curve.geometry(s)
    minus, plus = (curve.geometry(s + sign * h) for sign in [-1, 1])
    np.testing.assert_allclose((plus[0] - minus[0]) / (2 * h), v, atol=1e-8)
    np.testing.assert_allclose((plus[1] - minus[1]) / (2 * h), acc, atol=1e-8)
    np.testing.assert_allclose((minus[3].inv() * plus[3]).as_rotvec() / (2 * h), w, atol=1e-8)
    np.testing.assert_allclose((plus[4] - minus[4]) / (2 * h), dw, atol=1e-8)
    assert np.linalg.matrix_rank(w) == 3
    assert len(R) == len(s)
    p, v, acc, _, w, dw = curve.geometry(np.array([0.0, 1.0]))
    np.testing.assert_allclose(p, 0.01 * curve.gates[[0, -1], :3], atol=1.0e-12)
    np.testing.assert_allclose([v, acc, w, dw], 0.0, atol=1.0e-11)


def test_affine_six_axis_clock_matches_inverse_dynamics():
    rig, supply, q, _, curve, pace = setup("mixed")
    facets, _ = hull(rig.geometry(q, extra=GUARD).allocator(supply))
    inertia = Connection(rig.m).matrices(q[None])[0, :, :3]
    assert pace.duration < 0.85 * pace.uniform
    t = np.linspace(0.0, pace.duration, 3001)
    p, v, acc, R, w, alpha = desired(curve, pace, t)
    phase, ds, dds = pace.sample(t)
    assert ds.min() > 0 and np.diff(phase).min() > 0
    wrench = (
        np.column_stack([rig.mass * R.inv().apply(acc), alpha @ inertia.T + np.cross(w, w @ inertia.T)])
        * 0.001
    )
    c, d = curve.loads(phase, rig.mass, inertia)
    np.testing.assert_allclose(wrench, c * ds[:, None] ** 2 + d * 2 * dds[:, None], atol=5.0e-10)
    peak = max((k @ facets.T).max() for k in np.array_split(wrench, 40))
    assert 0.79 < peak < 0.8001 and abs(peak - pace.peak) < 0.0001
    assert np.allclose(p[0], 0.0) and np.allclose(v[[0, -1]], 0.0)


@pytest.mark.parametrize("base, matched", [("curveoff", "curvematch"), ("rapidoff", "rapidmatch")])
def test_shoulder_comparison_is_really_same_motion_at_same_times(base, matched):
    archive = OUT / "flights"

    def stats(name):
        return json.loads((archive / f"omni_{name}.json").read_text())["stats"]

    off, on = stats(base), stats(matched)
    assert on["pace_from_off"] and off["mount"] == "off"
    assert on["gate_s"] == off["gate_s"] and on["coeff"] == off["coeff"]
    assert on["fuel_kg"] < off["fuel_kg"] and min(on["gate_v"][1:-1]) > 0.01
    np.testing.assert_allclose(on["gate_v"], off["gate_v"], atol=1e-8)
    with np.load(archive / f"omni_{base}.npz") as a, np.load(archive / f"omni_{matched}.npz") as b:
        np.testing.assert_array_equal(a["t"], b["t"])
        np.testing.assert_array_equal(a["reference"][:, :13], b["reference"][:, :13])
        assert np.max(abs(a["jet_force"][:, -6:])) == 0.0
        assert np.max(abs(b["jet_force"][:, -6:])) > 300.0
        for rec in (a, b):
            ref = rec["reference"]
            assert ref.shape == (len(rec["t"]), 16)
            distance = np.linalg.norm(rec["com"] - rec["com"][0] - ref[:, :3], axis=1)
            np.testing.assert_allclose(distance, ref[:, 13], atol=1.0e-11)
            theta = np.rad2deg(
                (rotation(ref[:, 6:10]).inv() * rotation(rec["qpos"][:, 3:7])).magnitude()
            )
            np.testing.assert_allclose(theta, ref[:, 14], atol=1.0e-10)
            assert np.all(np.diff(ref[:, 15]) >= 0.0) and 1.643 < ref[-1, 15] < 1.645
            assert np.max(ref[:, 13]) < 1.0e-4 and np.max(theta) < 1.0e-3


def test_curve_compare_and_hold_matrix():
    rows = list(csv.DictReader((OUT / "curves.csv").read_text().splitlines()))
    assert len(rows) == len(STANCES) * len(CONFIGS)
    for name in STANCES:
        subset = {(r["mount"], r["schedule"]): r for r in rows if r["stance"] == name}
        assert set(subset) == set(CONFIGS)
        off = subset["off", "adaptive"]
        matched = subset["arm", "matched"]
        assert float(off["fuel_kg"]) >= float(matched["fuel_kg"])
        assert np.isclose(float(off["total_s"]), float(matched["total_s"]))
        for r in subset.values():
            assert r["passed"] == "True" and r["arrived"] == "True" and int(r["clipped"]) == 0
            assert float(r["curve_peak"]) <= 0.8 + 1e-7 and float(r["min_gate_m_s"]) > 0.01
            assert float(r["error_mm"]) < 0.1 and float(r["error_deg"]) < 0.001


def test_closed_curve_from_rest_after_deployment():
    gates = [[0] * 6, [3, -2, 1, 1, -1, 1], [5, 3, 2, -1, 1, 2], [0] * 6]
    f = fly_curve("rapid", warm=False, curve=Curve(gates))
    assert f.stats["arrived"] and f.stats["gate_s"][0] > 0
    assert f.stats["curve_length_m"] > 0.1 and not f.stats["clipped"]
    rec, d = measured(f)
    ref = d["reference"]
    assert np.max(ref[:, 13]) < 0.0001 and np.max(ref[:, 14]) < 0.001
    np.testing.assert_allclose(ref[[0, -1], :3], 0.0, atol=1.0e-12)
    assert np.all(ref[d["t"] < f.stats["prep_s"] - 1.0e-7, 15] == 0.0)
    out = playback(rec, d)
    assert len(out["frames"][0]) == 113
    assert out["frames"][-1][-1] == pytest.approx(f.stats["curve_length_m"])
    with pytest.raises(ValueError):
        Curve([[0] * 6] * 3)
