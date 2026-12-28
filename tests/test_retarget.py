"""Check composable in-flight controls, geometry, resource budgets and archive coverage."""

from itertools import product

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from ambac.course import read
from ambac.mission import Weights
from ambac.retarget import AXES, OUT, Window, phase_map, target_vector
from ambac.retarget_audit import evaluate, table, use
from ambac.spatial import rotation
from ambac.switch_plan import solve


def test_inverse_clock_is_monotone_even_for_last_moments():
    s = np.r_[0, np.geomspace(1e-14, 1e-3, 120), np.linspace(0.002, 1, 2049)]
    for remaining, delay in product((0.0504, 0.064, 0.32, 2.08, 29.4), (0.0, 1.0, 3.0, 8.0, 12.0)):
        p, v, a = phase_map(s, remaining, delay)
        total = remaining + delay
        np.testing.assert_allclose(
            p * remaining + delay * p**3 * (2 - p), s * total, atol=1e-12, rtol=1e-12
        )
        assert p[0] == 0 and p[-1] == pytest.approx(1)
        assert min(np.diff(p)) > 0 and min(v) > 0
        assert a[0] == 0 and a[-1] == pytest.approx(0, abs=1e-10)
        assert v[0] == pytest.approx(total / remaining)
    for args in [(s, 0, 1), (s, 1, -1), (np.array([-0.1]), 1, 1)]:
        with pytest.raises(ValueError):
            phase_map(*args)


def test_shift_axis_scale_and_sign():
    np.testing.assert_allclose(target_vector([1e300, -1e300, 0], 10), target_vector([1, -1, 0], 10))
    with pytest.raises(ValueError):
        target_vector([0, 0, 0], 10)
    with pytest.raises(ValueError):
        target_vector([0, 1, 0], np.nan)


@pytest.mark.parametrize(
    "key,method", [("x_1_15", "overlap"), ("diag_6_35", "tail"), ("x_12_90", "curve")]
)
def test_frozen_commands_keep_target_and_full_state(key, method):
    src = OUT / "verified" / (key + ".json")
    r = read(src)
    axis, angle, at = key.rsplit("_", 2)
    assert r["method"] == method
    w = Window(float(at) / 100, 3.20)
    p = r["proposal"]
    c = use(w, method, p)
    dest = w.old * Rotation.from_rotvec(target_vector(AXES[axis], float(angle)))
    assert (dest.inv() * rotation(p["goal"])).magnitude() < 1e-8
    bad = dict(p, stats={**p["stats"], "total_s": 1.0})
    with pytest.raises(ValueError, match="clock"):
        c.verify(bad)
    assert evaluate(src) < 1.0e-5


def test_no_hidden_omissions_in_retarget_sweep():
    records = table("verified.csv")
    wanted = {
        f"{axis}_{angle}_{pct}"
        for axis, angle, pct in product(AXES, (1, 3, 6, 12), (15, 35, 55, 75, 90))
    }
    assert {r["request"] for r in records} == wanted
    assert len(records) == len(wanted) == 120
    for r in records:
        assert float(r["peak_torque_Nm"]) <= 100000 and float(r["peak_rate_deg_s"]) <= 90
        assert float(r["share"]) == 1 and float(r["propellant_kg"]) == 0
        assert float(r["reserve"]) >= 0.1 - 1e-7
        assert float(r["tail_bound_m"]) > 0 and float(r["clearance_m"]) > 0
        assert (
            max(float(r[k]) for k in ("step_refinement_deg", "hold_error_deg", "hold_omega_deg_s"))
            < 0.001
        )
        assert (
            max(float(r[k]) for k in ("position_jump_rad", "rate_jump_rad_s", "accel_jump_rad_s2"))
            < 1e-6
        )
    stats = read(OUT / "audit.json")
    assert stats["before_deadline"] == sum(float(r["extra_s"]) < 1.0e-6 for r in records)
    assert stats["faster_than_wait"] == sum(float(r["wait_s"]) > float(r["total_s"]) for r in records)


def test_custom_command_uses_weights_and_preserves_actual_switch_state(tmp_path):
    params = dict(axis=[1, 0, 0], angle=12, switch=0.90, mode="ambac", weights=[2, 3, 4])
    name, c = solve(params, interactive=True, folder=tmp_path)[0]
    assert name in read(tmp_path / "index.json")["cases"]
    assert c.method == "curve"
    s = c.stats
    np.testing.assert_array_equal(c.runs[0].data["qvel"][-1], c.runs[1].data["qvel"][0])
    np.testing.assert_array_equal(c.runs[0].data["qpos"][-1], c.runs[1].data["qpos"][0])
    assert s["propellant_kg"] == 0.0
    assert s["loss"] == pytest.approx(Weights(2, 3, 4).loss(0.0, s["work_J"], s["total_s"]))
    assert s["switch_s"] == pytest.approx(2.88)
    assert s["total_s"] == pytest.approx(5.8)
    assert c.viewer()["frames"][-1][0] == pytest.approx(7.8)
