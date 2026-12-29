"""Match alternative starts without pooling missing targets or execution clocks."""

import pytest

from scripts.conference import recovery
from scripts.conference.media import read
from scripts.conference.recovery_summary import DATA, read_record, report


@pytest.mark.parametrize("name", recovery.SUITES)
def test_preserve_and_recompute_alternative_records(name):
    record = read_record(name)
    actual = report(name, record)
    stored = read(DATA / "recovery.json")["studies"][name]
    assert actual == {k: v for k, v in stored.items() if k != "sha256"}
    comparison = actual["comparison"]
    assert comparison["left_counts"]["tasks"] == comparison["right_counts"]["tasks"] == 240
    assert comparison["identical"] == comparison["passed"]["both"]
    assert not comparison["losses"]
    for summary in ("left_counts", "right_counts"):
        r = comparison[summary]
        assert r["success"] + r["failure"] + r["unknown"] == r["tasks"]
    record["results"][0]["request"]["goal"]["relative_rotvec_deg"][1] += 1
    with pytest.raises(ValueError):
        report(name, record)


def test_expanded_search_on_repeated_targets():
    c = read(DATA / "recovery.json")["studies"]["retry"]["comparison"]
    assert c["passed"] == dict(both=151, left=0, right=41, neither=48)
    assert c["new"]["vehicles"] == {"oggo": 23, "zeong": 17, "ball": 1}
    assert c["new"]["additional_shapes"] == {"1": 26, "2": 9, "3": 1, "4": 5}
    assert c["timely"] == dict(both=40, left=0, right=0, neither=200)


def test_new_set_keeps_one_mixed_step_unresolved():
    c = read(DATA / "recovery.json")["studies"]["general"]["comparison"]
    assert c["passed"] == dict(both=167, left=0, right=35, neither=38)
    assert c["timely"] == dict(both=48, left=0, right=0, neither=192)
    assert c["new"]["vehicles"] == {"ball": 1, "zeong": 19, "oggo": 15}
    rows = read_record("general")["results"]
    for mode in ("anticipate", "neighbours"):
        pair = [r for r in rows if r["case"] == 183 and r["mode"] == mode]
        assert [r["outcome"] for r in pair] == ["unknown", "success"]
        assert pair[1]["measurements"]["cutoff_s"] == pytest.approx(82.32)
