"""Pair only like tasks and clocks when comparing the three actuator policies."""

import json
from collections import Counter

import numpy as np
import pytest

from ambac.twin import ROOT
from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.design_data import ORDER
from scripts.conference.envelope import gains

DATA = ROOT / "results/conference/data"


def read(name):
    return json.loads((DATA / f"{name}.json").read_text())


def test_three_recipes_per_vehicle_and_axis_without_deleting_rejections():
    study = read("envelope")
    assert study["method"] == file_digest(ROOT / "scripts/conference/envelope.py")
    assert study["comparison"] == file_digest(ROOT / "ambac/twin/ms_comparison.py")
    sources = ("sphere", "practice", "expanded", "shapes", "jet_sphere", "powered")
    for name in sources:
        assert study[name] == file_digest(DATA / f"{name}.json")
    inputs = digest({k: study[k] for k in (*sources, "method", "comparison")})
    assert study["gains"] == gains()
    rows = study["results"]
    assert study["work"] == len(rows) == 390
    assert {(r["mode"], r["vehicle"], r["axis"]) for r in rows} == {
        (m, k, i) for m in ("limbs", "hybrid", "jets") for k in ORDER for i in range(26)
    }
    for r in rows:
        assert r["inputs"] == inputs and r["direction"] == DIRECTIONS[r["axis"]].tolist()
        assert (
            r["gain"] == {"limbs": None, "hybrid": study["gains"][r["vehicle"]], "jets": 0.0}[r["mode"]]
        )
    counts = Counter((r["vehicle"], r.get("reason", "").split(" ")[0]) for r in rows if "reason" in r)
    assert counts == {("zaku", "no"): 8, ("zeong", "Collision"): 6}
    assert all(
        "allocation failed" in r["attempts"][0][-1]
        for r in rows
        if r.get("reason") == "no matched witness"
    )


def test_common_limb_clock_keeps_the_shape_and_matches_work_scaling():
    records = [r for name in ("sphere", "practice", "expanded") for r in read(name)["results"]]
    shapes = read("shapes")["trajectories"]
    checks = 0
    for r in read("envelope")["results"]:
        if r["mode"] != "limbs":
            continue
        k = f"{r['vehicle']}-{r['axis']:02d}"
        src = records[shapes[k]["index"]]
        assert src["controls"] == r["controls"] and src["time_s"] == r["original_s"]
        if not src["on_time"]:
            assert r["omitted"] == "original_exceeds_deadline" and "matched" not in r
            continue
        a, b = r["matched"]
        assert a["step_s"] == pytest.approx(b["step_s"] * 2)
        for result in (a, b):
            assert result["target_error_deg"] <= 0.001 and result["hold_rate_deg_s"] <= 0.001
            assert result["path_margin"] >= 0.01 - 1.0e-6 and result["coast_s"] == pytest.approx(2)
        assert b["work_kJ"] == pytest.approx(
            src["refined"]["work_kJ"] * (src["time_s"] / 18) ** 2, rel=2.0e-4
        )
        checks += 1
    assert checks == 108


def test_paired_fuel_and_time_are_different_comparisons():
    jets = {(r["vehicle"], r["axis"]): r["readings"] for r in read("jet_sphere")["results"]}
    rows = read("envelope")["results"]
    quick = {}
    for r in rows:
        if r["mode"] == "limbs" or "reason" in r:
            continue
        key = r["vehicle"], r["axis"]
        matched = jets[key] if r["mode"] == "jets" else r["matched"]
        if r["mode"] == "jets":
            assert digest(matched) == r["jet_reference"]
        for pair in (matched, r["quick"]):
            assert len(pair) == 2 and pair[0]["step_s"] == pytest.approx(pair[1]["step_s"] * 2)
            for q in pair:
                assert q["gain"] == r["gain"] and q["vehicle"] == r["vehicle"]
                assert q["hold_s"] == pytest.approx(2.0)
                assert max(q["error_deg"], q["drift_deg"], q["spin_deg_s"]) <= 0.001
                assert q["kg_2000"] == pytest.approx(q["scalar_Ns"] / (9.80665 * 2000))
        assert matched[1]["time_s"] == 18.0
        assert (r["bracket_ticks"][1] - r["bracket_ticks"][0]) == 1
        assert r["quick"][1]["time_s"] == pytest.approx(r["bracket_ticks"][1] * 0.04)
        quick[r["mode"], key] = r["bracket_ticks"][1]
    delta = []
    savings = []
    for r in rows:
        if r["mode"] != "hybrid" or "matched" not in r:
            continue
        key = r["vehicle"], r["axis"]
        delta.append(np.sign(quick["hybrid", key] - quick["jets", key]))
        savings.append(r["matched"][1]["kg_2000"] < jets[key][1]["kg_2000"])
    assert len(quick) == 246 and Counter(delta) == {-1: 51, 0: 12, 1: 53}
    assert sum(savings) == 93
