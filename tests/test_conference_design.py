"""Conserved gross mass, geometry and provenance of the finite-angle comparisons."""

import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from ambac.twin import ROOT
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.design_data import ORDER
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import TARGET
from ambac.twin.ms_trim import FLIGHT
from scripts.conference.distribution import FRACTIONS, METHODS, design, fixed_path

BASE = ROOT / "results/conference/data"


def read(name):
    return json.loads((BASE / f"{name}.json").read_text())


@pytest.mark.parametrize("key", ORDER)
def test_redistribution_is_a_different_model_not_a_change_to_the_cached_vehicle(key):
    nominal = initial(key + FLIGHT[key][0])[1]
    m = nominal.m
    mass = m.body_mass.copy()
    inertia = m.body_inertia.copy()
    total = mass.sum()
    for f in FRACTIONS:
        job, ch, inv = design(key, f)
        assert job.craft.plant.model is inv.rig.m and inv.rig.m is not m
        assert ch.T == 0
        np.testing.assert_allclose(ch.x.com, 0, atol=1e-10)
        expected = mass.copy()
        for k, fraction in [("hull", -1), ("fore_l", 0.5), ("fore_r", 0.5)]:
            expected[m.body(k).id] += fraction * f * total
        np.testing.assert_allclose(inv.rig.m.body_mass, expected)
        np.testing.assert_allclose(
            inv.rig.m.body_inertia * mass[:, None], inertia * expected[:, None], atol=1e-7
        )
        np.testing.assert_array_equal(m.geom_size, inv.rig.m.geom_size)
        np.testing.assert_array_equal(m.jnt_range, inv.rig.m.jnt_range)
        np.testing.assert_array_equal(m.body_mass, mass)
        np.testing.assert_array_equal(m.body_inertia, inertia)


def test_transfer_goal_is_never_changed_to_what_the_model_can_do():
    study = read("distribution")
    rows = study["results"]
    shapes = read("shapes")["trajectories"]
    assert study["method"] == file_digest(ROOT / "scripts/conference/distribution.py")
    assert study["sources"] == [file_digest(BASE / (name + ".json")) for name in ("sphere", "shapes")]
    assert len(rows) == 25
    assert {(r["vehicle"], r["shift"]) for r in rows} == {(k, f) for k in ORDER for f in FRACTIONS}
    for r in rows:
        controls = {k: v for k, v in shapes[r["vehicle"] + "-08"].items() if k != "index"}
        assert digest(controls) == r["original_controls"]
        for mode in METHODS:
            q = r[mode]
            assert q["task_passed"] == (mode != "original" or r["shift"] == 0)
            if "stage" in q:
                assert (mode, r["vehicle"], r["shift"], q["stage"]) == (
                    "original",
                    "oggo",
                    0.05,
                    "audit",
                )
                continue
            assert q["nominal"]["step_s"] == pytest.approx(2 * q["refined"]["step_s"])
            assert q["on_time"] == (q["task_passed"] and q["duration_s"] <= 18 + 1e-8)
            for f in ("nominal", "refined"):
                a = q[f]
                assert a["coast_s"] == pytest.approx(2)
                assert a["prediction_error_deg"] < 0.001
                assert a["path_margin"] >= 0.01 - 1e-6
                assert a["peak_torque"] <= 1.000001
                assert a["peak_rate"] <= 1.000001
                R = Rotation.from_rotvec(a["rotvec_deg"], degrees=True)
                assert np.rad2deg((TARGET.inv() * R).magnitude()) <= a["task_error_deg"] + 1e-8
                assert q["task_passed"] == (a["task_error_deg"] <= 0.001)
    assert [sum(r[k]["on_time"] for r in rows) for k in METHODS] == [5, 23, 23]


def test_connection_not_retiming_determines_the_transferred_angle():
    controls = read("shapes")["trajectories"]["ball-08"]
    controls.pop("index")
    for f in FRACTIONS:
        job, ch, inv = design("ball", f)
        path, expected = fixed_path(inv, ch, controls)
        times = [18, 24]
        for t in times:
            sample = path.path.sample(np.array([0.0, float(t)]), t)
            assert (sample.R[-1].inv() * expected).magnitude() < 1e-7
        assert ((expected.inv() * job.target).magnitude() > 1e-3) == bool(f)


def test_slowing_overloaded_shape_does_not_repair_the_wrong_endpoint():
    item = read("overload")
    assert file_digest(BASE / "distribution.json") == item["source"]
    assert file_digest(ROOT / "scripts/conference/overload.py") == item["method"]
    assert not item["measured"]["task_passed"]
    for k in ("nominal", "refined"):
        low = item["measured"][k]
        high = item["estimated_at_18s"][k]
        assert low["peak_torque"] < 1
        assert high["relative_torque"] == pytest.approx(low["peak_torque"] * (24 / 18) ** 2)
        assert high["relative_torque"] > 1 > high["relative_rate"]
        assert low["task_error_deg"] == pytest.approx(high["predicted_error_deg"], abs=1e-5)
        assert low["task_error_deg"] > 20
