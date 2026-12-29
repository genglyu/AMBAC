"""Sharing work must preserve calls to the measurement gate and the decision outcome."""

from collections import Counter
from copy import deepcopy

import pytest

from ambac.twin.control.adaptive import rehearse
from ambac.twin.control.adaptive.path import Motion
from ambac.twin.controller import adapt
from scripts.conference import rollouts
from scripts.conference.media import read
from scripts.conference.recovery_summary import DATA
from scripts.conference.rollout_summary import read_record, report


def test_time_matched_pairs_and_reconstruct_all_statistics():
    rec = read_record("reuse")
    tab = read(DATA / "rollouts.json")["studies"]["reuse"]
    assert report("reuse", rec) == {k: v for k, v in tab.items() if k != "sha256"}
    c = tab["comparison"]
    assert tab["runs"] == 360
    assert c["passed"] == dict(both=78, left=0, right=0, neither=12)
    assert c["identical"] == 78 and c["timely"]["both"] == 18
    for step in (5000, 2500):
        samples = [r for r in rec["results"] if r["step_us"] == step and r["mode"] == "shared"]
        assert Counter(r["vehicle"] for r in samples) == dict(ball=30, zeong=30, oggo=30)
        assert Counter(len(r.get("reused", [])) for r in samples) == {0: 12, 1: 56, 2: 22}
        stats = tab["timing"][str(step)]
        assert stats["frame_to_advice_ms"]["right"]["n"] == 78
        assert stats["wall_s"]["right"]["n"] == 90
        assert stats["unique"] == 136 and stats["reused"] == 100


@pytest.mark.parametrize("change", ["fresh", "other", "time"])
def test_detect_changed_outcomes_and_inconsistent_savings(change):
    rec = read_record("reuse")
    r = next(r for r in rec["results"] if r.get("reused"))
    if change == "fresh":
        r["measurements"]["target_error_deg"] *= 2
    elif change == "other":
        r["reused"].append("not reviewed")
    else:
        r["frame_to_advice_ms"] = -2
    with pytest.raises(ValueError):
        report("reuse", rec)


def test_same_decision_can_share_rollout_but_next_call_must_predict_again(monkeypatch):
    t = next(r for r in rollouts.tasks("reuse") if r["case"] == 10 and r["mode"] == "shared")
    calls = []
    forecast = rehearse.forecast

    def count(*args):
        if isinstance(args[3], Motion):
            calls.append(args[3].name)
        return forecast(*args)

    monkeypatch.setattr(rehearse, "forecast", count)
    trace = []
    for mode in ("checked", "shared", "shared"):
        calls.clear()
        z = adapt(
            t["request"], t["scene"], noise=t["noise"], seed=t["seed"], adviser=rollouts.guide(mode)
        )
        assert z.report["weftlark"]["outcome"] == "success"
        assert z.report["weftlark"]["physical_outcome"] == "unknown"
        trace.append((deepcopy(calls), z.report["weftlark"]["run"]))
    assert len({r for _, r in trace}) == 3
    a, b, c = [v for v, _ in trace]
    assert a == 2 * b and b == c and len(c) == 1
