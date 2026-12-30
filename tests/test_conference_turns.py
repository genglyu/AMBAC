"""Check signed rotation accounting, original schedules and intervention labels."""

from collections import Counter
from copy import deepcopy

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("casadi")

from scripts.conference import delegated
from scripts.conference import turn_split as ts
from scripts.conference.media import read


@pytest.fixture(scope="module")
def archive():
    return ts.load()


def test_analytic_rigid_body_calibration():
    model = mj.MjModel.from_xml_string(
        '<mujoco><worldbody><body><freejoint/><geom type="sphere" size="1" mass="2.5"/></body></worldbody></mujoco>'
    )
    rot = Rotation.from_rotvec([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
    p = np.column_stack((np.zeros((2, 3)), rot.as_quat(scalar_first=True)))
    v = np.tile([0.0, 0.0, 0.0, 1.0, 0.0, 0.0], (2, 1))
    h = np.tile([1.0, 0.0, 0.0], (2, 1))
    r, rates, tests = ts.separate(model, p, v, h)
    np.testing.assert_allclose(r[1], [1, 0, 0])
    np.testing.assert_allclose(rates[:, :, 0], 0)
    np.testing.assert_allclose(rates[:, :, 1], h, atol=1e-12)
    assert tests["matrix_Nms"] < 1e-12
    p[-1, 3:7] = [0, 1, 0, 0]
    with pytest.raises(ValueError, match="branch"):
        ts.separate(model, p, v, h)


def test_each_checked_winner_is_bound_to_the_fresh_execution(archive):
    reference = {r["label"]: r for r in read(delegated.PATH)["results"][:130]}
    seen = 0
    for r in archive:
        k, i, m = r["label"].split("-")
        outcome = reference[k + "-" + i]
        if m == outcome["choice"]["mode"]:
            assert r["choice"] == outcome["choice"]
            assert r["replays"][1]["trajectory"] == outcome["measured"]
            seen += 1
    assert seen == 70


def test_trace_vector_and_limiting_cases(archive):
    assert len(archive) == 139
    counts = Counter(t["choice"]["mode"] for t in archive)
    assert counts == dict(limbs=5, jets=5, both=129)
    for t in archive:
        for row in t["replays"]:
            assert row["closure_deg"] < 8.81e-5
            assert row["matrix_Nms"] < 2e-9
            assert row["angle_peak_deg"] < 37.27
            assert row["rate_rad_s"] < 2e-15
            mode = t["choice"]["mode"]
            if mode != "both":
                assert abs(row["shape_deg" if mode == "jets" else "momentum_deg"]) < 1e-8
        a, b = t["replays"]
        np.testing.assert_allclose(a["integrated_deg"], b["integrated_deg"], atol=2.14e-7, rtol=0)
    assert {t["label"] for t in archive if t["replays"][1]["shape_deg"] < -1e-4} == {
        "zeong-00-both",
        "zeong-19-both",
    }


def test_shutdown_is_not_replanning(archive):
    selection = read(ts.selection.PATH)["vehicles"]
    joint = [r for r in archive if r["choice"]["mode"] == "both"]
    for t in joint:
        a, b = t["replays"]
        assert a["valves"]["passed"] == b["valves"]["passed"]
        assert a["valves"].get("interrupted") == b["valves"].get("interrupted")
        for r in (a, b):
            assert not r["joints"]["passed"] and r["joints"]["error_deg"] > 0.001
    off = [r["replays"][-1]["valves"] for r in joint]
    assert sum(x["passed"] for x in off) == 43
    assert Counter(x["interrupted"] for x in off if "interrupted" in x) == {
        "Hardware limit": 9,
        "Smooth path needs contact feedback": 17,
    }
    assert sum(x.get("error_deg", 0) > 0.001 for x in off) == 60
    wins = []
    for r in joint:
        k, i, _ = r["label"].split("-")
        if selection[k][int(i)]["gain_ticks"] > 0:
            wins.append(r)
    assert len(wins) == 66 and not any(t["replays"][-1]["valves"]["passed"] for t in wins)


def test_interruption_and_singular_inputs_are_not_success(archive):
    slot = ("ball", 8, "both")
    row = deepcopy(next(t for t in archive if t["label"] == ts.name(slot)))
    row["replays"][1]["valves"]["error_deg"] = 0
    with pytest.raises(ValueError):
        ts.check(slot, row)


@pytest.mark.parametrize(
    "field,wrong",
    [
        ("shape_deg", 1),
        ("matrix_Nms", 2),
        ("rate_rad_s", 0.1),
        ("samples", 1),
        ("progress_deg", []),
        ("closure_deg", float("nan")),
    ],
)
def test_changed_decomposition_breaks_reproduction(archive, field, wrong):
    slot = ("zaku", 8, "both")
    row = deepcopy(next(t for t in archive if t["label"] == ts.name(slot)))
    row["replays"][1][field] = wrong
    with pytest.raises(ValueError):
        ts.check(slot, row)


def test_regenerate_csv_and_preserve_missing_readings(archive, tmp_path):
    path = tmp_path / "split.csv"
    ts.write_csv(archive, path)
    assert path.read_bytes() == ts.CSV.read_bytes()
    for r in ts.table(archive):
        if r["mode"] == "both" and r["vehicle"] == "ball":
            assert r["no_valves_coast_deg"] is None and not r["no_valves_pass"]
        if r["mode"] != "both":
            assert r["no_valves_pass"] is None
            assert r["no_joints_pass"] is None
