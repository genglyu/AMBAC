"""Paired sampling comparison, including both original and replicated contacts."""

import numpy as np
import pytest

from scripts.conference import optical_summary, sampling
from scripts.conference.media import read
from scripts.conference.sampling_summary import read_record, report
from scripts.conference.windows import NAMES, WITNESSES

DATA = optical_summary.DATA


@pytest.mark.parametrize("suite", sampling.SUITES)
def test_fresh_aggregation_with_unchanged_decision_rules(suite):
    rec = read_record(suite)
    actual = report(suite, rec)
    stored = read(DATA / "sampling.json")["studies"][suite]
    assert actual == {k: v for k, v in stored.items() if k != "sha256"}
    c = actual["comparison"]
    assert c["left_counts"]["tasks"] == c["right_counts"]["tasks"] == (40 if suite == "cargo" else 240)
    assert actual["runs"] == dict(cargo=80, loaded=960, transfer=480)[suite]
    assert sum(actual["fine"]["decisions"].values()) == actual["fine"]["milliseconds"]["n"]
    assert c["right_counts"]["failure"] == 0
    r = next(
        p
        for r in rec["results"]
        if r["mode"] in ("checked", "interior")
        for p in r.get("previews", [])
        if p["applied"]
    )
    r["interior_gap_m"] = 0.00799
    with pytest.raises(ValueError, match="interior check"):
        report(suite, rec)


def test_distinguish_cargo_diagnosis_and_new_draws():
    rows = read(DATA / "sampling.json")["studies"]
    assert rows["cargo"]["comparison"]["gains"] == [27]
    assert rows["cargo"]["comparison"]["timely"] == dict(both=20, left=0, right=0, neither=20)
    tab = rows["loaded"]
    comp = tab["comparison"]
    assert comp["passed"] == dict(both=224, left=0, right=1, neither=15)
    assert comp["gains"] == [122] and comp["new"]["groups"] == dict(near=1)
    assert comp["timely"] == dict(both=3, left=0, right=0, neither=237)
    assert tab["fine"]["rejections"] == 23 and len(tab["fine"]["cases"]) == 10
    assert comp["identical"] == 215
    rec = read_record("loaded")
    p = next(
        p for r in rec["results"] for p in r.get("previews", []) if p.get("kept") == "interior_clearance"
    )
    p["interior_at_s"] = None
    with pytest.raises(ValueError, match="veto witness"):
        report("loaded", rec)


@pytest.mark.parametrize("suite,i,modes", WITNESSES)
def test_two_distances_on_both_sides_of_intersection(suite, i, modes):
    w = read(DATA / "windows.json")
    assert w["names"] == NAMES
    rows = [r for r in w["results"] if r["batch"] == suite]
    assert len(rows) == 12
    rec = read_record(suite)["results"]
    if suite == "cargo":
        rec.extend(optical_summary.read_record("cargo")["results"])
    for dt in (5000, 2500):
        selected = [r for r in rows if r["coarse_us"] == dt]
        assert len({r["survey"] for r in selected}) == 1
        for j, mode in enumerate(modes):
            original = next(
                r for r in rec if r["case"] == i and r["mode"] == mode and r["step_us"] == dt
            )
            local = [r for r in selected if r["mode"] == mode]
            assert [r["refined_us"] for r in local] == [dt, 125, 25]
            for r in local:
                assert r["commands"] == original["rebuilt"]
                assert r["survey"] == original["survey"]
                np.testing.assert_allclose(np.diff(r["t_s"]), r["refined_us"] * 1e-6, atol=1e-12)
                np.testing.assert_array_equal(np.sign(r["sat_mm"]), np.sign(r["engine_mm"]))
                assert min(r["sat_mm"][0], r["sat_mm"][-1]) > 8
                assert r["max_pose_component_error"] < 1e-10
            fine = local[-1]
            if not j:
                assert fine["first_last_s"] == pytest.approx(
                    [85.183025, 85.19185] if i == 27 else [85.187975, 85.1921], abs=1e-9
                )
                assert min(fine["engine_mm"]) == pytest.approx(
                    -4.4205 if i == 27 else -2.0508, abs=0.0003
                )
            else:
                assert fine["minimum_mm"] > 16 and min(fine["engine_mm"]) > 19
