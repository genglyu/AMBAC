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
    assert sum(s["runs"] for s in BASE.values()) == 4224
    solo = BASE["solo"]["factors"]
    for mode, expected in [("repair", (10, 10, 0, 146)), ("practice", (115, 38, 2, 39))]:
        assert tuple(solo[mode][k] for k in ("success", "within_18s", "failure", "unknown")) == expected
    assert BASE["directions"]["comparisons"]["repair-practice"]["passed"] == dict(
        both=63, left=1, right=8, neither=8
    )
    assert BASE["blind"]["factors"]["practice"]["failure"] == 1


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
