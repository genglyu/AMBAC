"""Check the provenance and matched denominators of the camera-only intervention study."""

from collections import Counter

import numpy as np
import pytest

from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.gate import digest, file_digest
from scripts.conference import limbs
from scripts.conference.media import ROOT, read
from scripts.conference.optical import STROKES, SUITES
from scripts.conference.optical_summary import DATA, read_record, report

if not (DATA / "optical.json").exists():
    pytest.skip("Retired optical study tables are not calibration data", allow_module_level=True)

BASE = read(DATA / "optical.json")["studies"]


def test_practice_proposals_include_unsolved_directions():
    training = read(DATA / "stroke_training.json")
    context = {k: v for k, v in training.items() if k != "results"}
    book = read(STROKES)
    assert digest(context) == book["context"]
    assert limbs.STARTS.keys() == context["starts"].keys()
    assert digest(limbs.STARTS) == digest(context["starts"])
    np.testing.assert_array_equal(DIRECTIONS, context["axes"])
    for name, ref in context["code"].items():
        folder = ROOT / "ambac/twin/control"
        if name == "limbs.py":
            folder = ROOT / "scripts/conference"
        elif name == "body.py":
            folder /= "adaptive"
        assert file_digest(folder / name) == ref
    rows = training["results"]
    assert len(rows) == len({r["id"] for r in rows}) == 156
    assert all(r["context"] == book["context"] for r in rows)
    assert sum(r["attempts"][-1].get("duration_s", 81) < 81 for r in rows) == 143
    assert Counter(r["vehicle"] for r in book["strokes"]) == {
        "oggo_ms_rcs": 47,
        "ball_ms_crown": 52,
        "zeong_ms_wire": 44,
    }
    assert len({(r["vehicle"], r["direction"], r["missing"]) for r in book["strokes"]}) == 143


@pytest.mark.parametrize("name", SUITES)
def test_reconstruct_complete_panels(name):
    info = BASE[name]
    rows = read_record(name)
    assert report(name, rows) == {k: v for k, v in info.items() if k != "sha256"}
    for f in info["factors"].values():
        assert f["within_18s"] <= f["success"]
        assert f["tasks"] == f["success"] + f["unknown"] + f["failure"]
        assert f["reconstructed"] + f["steps"].get("unknown", 0) == f["tasks"] * 2
        assert f["verified_writes"] <= f["writes"]
    rows["results"][1]["step_us"] = 100
    with pytest.raises(ValueError):
        report(name, rows)


def test_unknown_and_rejected_after_execution_remain_distinct():
    assert sum(s["runs"] for s in BASE.values()) == 7428
    assert (
        sum(
            f["tasks"] * 2
            for name, s in BASE.items()
            if name != "fresh"
            for mode, f in s["factors"].items()
            if mode not in ("angle", "predict", "anticipate")
        )
        == 4224
    )
    solo = BASE["solo"]["factors"]
    for mode, expected in [("repair", (10, 10, 0, 146)), ("practice", (115, 38, 2, 39))]:
        assert tuple(solo[mode][k] for k in ("success", "within_18s", "failure", "unknown")) == expected
    assert BASE["directions"]["comparisons"]["repair-practice"]["passed"] == dict(
        both=63, left=1, right=8, neither=8
    )
    assert BASE["blind"]["factors"]["practice"]["failure"] == 1


def test_new_directions_are_paired_and_conditioned_on_completion():
    panel = BASE["fresh"]
    assert panel["comparisons"]["practice-anticipate"]["passed"] == dict(
        both=138, left=0, right=13, neither=89
    )
    assert panel["comparisons"]["angle-anticipate"]["timely"] == dict(
        both=40, left=0, right=0, neither=200
    )
    assert panel["factors"]["practice"]["failure"] == 4
    assert panel["factors"]["anticipate"]["failure"] == 0
    fine = {(r["case"], r["mode"]): r for r in read_record("fresh")["results"] if r["step_us"] == 2500}
    pairs = [
        (fine[i, "angle"], fine[i, "anticipate"])
        for i in range(240)
        if fine[i, "anticipate"]["outcome"] == "success"
    ]
    assert len(pairs) == 151
    assert sum(a["at_trim_deg"] > b["at_trim_deg"] for a, b in pairs) == 146
    for a, b in pairs:
        assert a["survey"] == b["survey"]
        assert len(a["previews"]) == len(b["previews"]) == 4
        assert all(not x["delta_kg"] for x in a["previews"])
        assert b["previews"][-1]["delta_kg"]


def test_a_better_terminal_angle_can_still_cost_clearance():
    records = read_record("cargo")["results"]
    for step in (2500, 5000):
        case = {r["mode"]: r for r in records if r["case"] == 27 and r["step_us"] == step}
        before, after = case["practice"], case["anticipate"]
        assert before["outcome"] == "success" and after["outcome"] == "failure"
        assert before["at_trim_deg"] > after["at_trim_deg"]
        assert "constraints.registered_boxes" in after["failed"]
        assert after["measurements"]["box_gap_capped_m"] < -0.004


def test_two_millisecond_intersection_is_not_pooled_away():
    rows = read_record("panel")["results"]
    old, refined = [r for r in rows if r["case"] == 17 and r["mode"] == "sparse"]
    assert old["outcome"] == "success" and refined["outcome"] == "failure"
    assert old["measurements"]["box_gap_capped_m"] > 0
    assert refined["measurements"]["box_gap_capped_m"] < -0.002
    assert "constraints.registered_boxes" in refined["failed"]
    assert refined["measurements"]["target_error_deg"] < 0.001
    for r in rows:
        if r["mode"] == "practice":
            assert r["outcome"] == "success"
            if r["used_shape"]:
                assert r["interleaved_m"] >= 0.008
                assert r["trim_s"] < r["measurements"]["cutoff_s"]
