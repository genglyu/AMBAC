"""Physical counterexamples and finite-search accounting used in the manuscript."""

import json
from collections import Counter

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from ambac.twin import ROOT
from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.design_data import ORDER
from ambac.twin.ms_comparison import ASSETS, TARGET, load_case
from scripts.conference.expand import inputs
from scripts.conference.holonomy import connection, predict
from scripts.conference.library import reproduce

BASE = ROOT / "results/conference/data"


def read(name):
    return json.loads((BASE / f"{name}.json").read_text())


def test_six_axis_connection_curvature_and_limits():
    alpha, gamma = np.deg2rad([25.0, 21.0])
    h = 1e-5
    gain, curvature, inertia = connection(alpha, gamma)
    assert gain < 0 < inertia
    derivative = (connection(alpha, gamma - h)[0] - connection(alpha, gamma + h)[0]) / (2 * h)
    assert curvature == pytest.approx(derivative, rel=1e-8)
    assert abs(predict(0, 35)) < 1e-10
    assert abs(predict(53.88, 0)) < 1e-10
    assert predict(53.88, 35) == pytest.approx(-predict(-53.88, 35), abs=1e-10)


def test_equal_clock_zero_thrust_closed_shapes():
    z = read("holonomy")
    assert file_digest(ROOT / "ambac/vehicle.xml") == z["vehicle"]
    assert max(z["shoulder_difference_rad"], z["reverse_difference_rad"]) < 1e-8
    for tag, target in [("swing", 0), ("spread", 0), ("loop", 15), ("back", -15)]:
        case = z["cases"][tag]
        assert len(case["trials"]) == 2
        assert case["yaw_formula_deg"] == pytest.approx(target, abs=1e-6)
        for sample in case["trials"]:
            m = sample["measurement"]
            assert m["duration_s"] == pytest.approx(9.24)
            assert m["yaw_deg"] == pytest.approx(target, abs=1e-6)
            assert m["impulse_Ns"] == 0
            assert m["joint_closure_deg"] < 1e-4
            assert sample["max_rate_discrepancy_rad_s"] < 1e-8
    assert z["cases"]["open"]["trials"][1]["measurement"]["joint_closure_deg"] > 49.9


def test_coast_uses_velocity_and_whole_observation_window():
    z = read("coast")
    assert file_digest(BASE / "maneuvers.json") == z["source"]
    for r in z["trials"]:
        assert r["initial_error_deg"] <= 0.001
        assert r["at_s"][-1] == pytest.approx(2)
        early = r["cut_s"] < 0.64
        assert r["passed"] != early
        assert (r["initial_spin_deg_s"] > 0.5) == early
        assert (r["max_error_deg"] > 1.0) == early
        assert (r["max_joint_drift_deg"] > 1) == early
        assert np.max(r["track"], axis=0)[0] <= r["max_error_deg"] + 1e-8


def test_retries_keep_all_unresolved_targets_and_provenance():
    previous, added = inputs(BASE / "sphere.json", BASE / "practice.json")
    expanded = read("expanded")
    library = read("shapes")
    for path, label in zip(library["sources"], ("sphere", "practice", "expanded"), strict=True):
        assert path == file_digest(BASE / (label + ".json"))
    assert len(added) == len(expanded["results"]) == 84
    runs = previous + expanded["results"]
    assert len(runs) == 412
    for stage in expanded["stages"]:
        feasible = {}
        for j, r in enumerate(runs[: stage["attempts"]]):
            if r["passed"]:
                assert r["refined"]["path_margin"] >= 0.01 - 1e-6
                feasible.setdefault(f"{r['vehicle']}-{r['axis']:02d}", []).append(j)
        assert len(feasible) == stage["solved"]
        assert stage["witness"] == {
            key: min(values, key=lambda j: runs[j]["time_s"]) for key, values in feasible.items()
        }
        assert stage["on_time"] == sum(runs[i]["time_s"] <= 18 + 1e-8 for i in stage["witness"].values())
    selected = expanded["stages"][-1]["witness"]
    assert selected.keys() == library["trajectories"].keys()
    for name, record in library["trajectories"].items():
        i = record["index"]
        assert i == selected[name]
        assert digest({k: v for k, v in record.items() if k != "index"}) == runs[i]["controls"]
    assert Counter(runs[i]["vehicle"] for i in selected.values() if not runs[i]["on_time"]) == {
        "zeong": 10,
        "oggo": 12,
    }


def test_one_shape_recheck_and_wrong_target_rejection():
    shapes = read("shapes")["trajectories"]
    coeff = shapes["rx78-08"]
    r = read("sphere")["results"][coeff["index"]]
    with pytest.raises(ValueError, match="Wrong shape"):
        reproduce(("rx78", 9, coeff, r))
    differences = reproduce(("rx78", 8, coeff, r))
    assert len(differences) >= 10
    assert differences["target_error_deg"] < 1e-7


@pytest.mark.parametrize("gain", [0.0, 0.25])
def test_nonbenchmark_nozzle_curve_reaches_requested_axis(gain):
    goal = Rotation.from_rotvec(DIRECTIONS[4] * np.pi / 6)
    job, _, c = load_case(ASSETS, "rx78", gain, target=goal)
    last = c.path.sample(np.array([c.T]), c.T)
    assert (job.target.inv() * TARGET).magnitude() > 0.1
    assert np.max((goal.inv() * last.R).magnitude()) < 1e-6


def test_fixed_nozzle_coverage_both_step_sizes():
    data = read("jet_sphere")
    assert data["time_s"] == 18
    records = data["results"]
    assert len(records) == 130
    assert {(r["vehicle"], r["axis"]) for r in records} == {(k, i) for k in ORDER for i in range(26)}
    for r in records:
        np.testing.assert_allclose(r["direction"], DIRECTIONS[r["axis"]], rtol=0, atol=1e-12)
        assert r["passed"] and not r["rejections"]
        first, last = r["readings"]
        assert first["step_s"] == pytest.approx(2 * last["step_s"])
        for s in (first, last):
            assert s["kind"] == "jets" and s["delta_joint_deg"] < 1e-6
            assert s["kg_2000"] > 0
            assert s["error_deg"] < 0.001 and s["spin_deg_s"] < 0.001 and s["hold_s"] >= 2 - 1e-8
            assert s["kg_2000"] == pytest.approx(s["scalar_Ns"] / 9.80665 / 2000)
