"""An old trajectory may initialize the solve, never certify another goal."""

import json
from collections import Counter
from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from ambac.twin import ROOT
from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.spline import SETTINGS, Search, candidate
from ambac.twin.control.tracking import evaluate
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import TARGET
from scripts.conference.practice import SEEDS, donors, score

DATA = ROOT / "results/conference/data"


def read(name):
    return json.loads((DATA / f"{name}.json").read_text())


def test_sagittal_reflection_is_axial_and_skips_query():
    options = donors(23, range(26))
    assert len(options) == 3
    dot, index, mirrored = options[0]
    assert dot == pytest.approx(1)
    assert index == 8 and mirrored
    np.testing.assert_allclose(DIRECTIONS[index] * [-1, 1, -1], DIRECTIONS[23])
    assert 23 not in {i for _, i, _ in options}
    assert len({i for _, i, _ in options}) == 3


@pytest.mark.parametrize("bad", [np.zeros((2, 6)), np.zeros(40), np.full((2, 20), np.nan)])
def test_basis_mismatch_rejected(bad):
    req, _, _, inv = initial("rx78")
    search = Search(inv, TARGET, SETTINGS[req.craft.name])
    with pytest.raises(ValueError, match="initial guess"):
        search.solve(bad)


def test_hint_is_resolved_for_new_direction():
    req, _, ch, inv = initial("rx78")
    job = replace(
        req,
        target=Rotation.from_rotvec(np.deg2rad(28) * DIRECTIONS[8]),
        bounds={"min_margin": 0.01},
        search="spline",
    )
    prior = candidate(replace(job, target=TARGET), ch, inv)
    source = np.asarray(prior.detail["offsets_rad"])
    s = source.copy()
    c = candidate(job, ch, inv, start=source)
    assert not np.allclose(c.detail["offsets_rad"], source)
    assert np.array_equal(source, s)
    for fine in (False, True):
        result, z = evaluate(job, ch, c, fine=fine)
        assert result["target_error_deg"] < 0.001
        assert not z["u"].any()
        assert result["coast_s"] == pytest.approx(2)


@pytest.mark.skipif(
    not (DATA / "practice.json").is_file(),
    reason="Requires the original pre-installation practice records",
)
def test_equal_budget_and_unmodified_history():
    first = read("sphere")
    trials = read("practice")
    assert trials["source"] == file_digest(DATA / "sphere.json")
    initial = {(r["vehicle"], r["axis"]): r for r in first["results"]}
    assert len(initial) == 130
    assert len(trials["results"]) == 198
    assert trials["summary"] == score(initial, trials["results"])
    assert sum(not v["on_time"] for v in initial.values()) == 33
    counts = Counter()
    for t in trials["results"]:
        k, i, m = t["vehicle"], t["axis"], t["strategy"]
        assert not initial[k, i]["on_time"]
        counts[k, i, m] += 1
        if m == "random":
            assert t["recipe"]["seed"] == SEEDS[t["rank"]]
            assert t["parent"] is None
        else:
            assert m == "memory"
            pool = [a for (v, a), row in initial.items() if v == k and row["passed"]]
            similarity, index, mirror = donors(i, pool)[t["rank"]]
            assert t["parent"] == dict(
                donor=index, mirror=mirror, similarity=similarity, controls=initial[k, index]["controls"]
            )
            assert i != index
            assert t["recipe"] == initial[k, i]["recipe"]
        if t["passed"]:
            assert t["on_time"] == (t["time_s"] <= first["deadline_s"] + 1e-8)
            for key in ("nominal", "refined"):
                assert t[key]["hold_rate_deg_s"] < 0.001
                assert t[key]["target_error_deg"] < 0.001
    assert len(counts) == 66 and set(counts.values()) == {3}
    for k, data in read("maneuvers")["vehicles"].items():
        assert digest(data["controls"]) == initial[k, 8]["controls"]
