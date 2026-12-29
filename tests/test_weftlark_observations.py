"""Experimental design checks for the sensor stress test."""

from collections import defaultdict

from ambac.twin.control.gate import digest
from scripts.study.adaptive_control import FAMILIES, cases
from scripts.study.adaptive_observations import NOISE, SCALES, crossed, summarize


def test_observation_design_preserves_paired_scenarios():
    blocks = defaultdict(list)
    original = cases(20261230, 6, 16)
    used = {c["group"] for batch in original.values() for c in batch}
    examples = list(crossed(20261231, 8))
    assert len(examples) == len(FAMILIES) * 8 * 2 * 3
    assert examples == list(crossed(20261231, 8))
    for c in examples:
        assert c["group"] not in used
        assert c["group"] == digest(dict(job=c["job"], scene=c["scene"]))
        blocks[c["block"]].append(c)
    assert len(blocks) == 40
    for block in blocks.values():
        assert len({c["group"] for c in block}) == 2
        assert len({c["seed"] for c in block}) == 1
        assert {(c["missing"], c["factor"]) for c in block} == {
            (m, f) for m in (True, False) for f in SCALES
        }
        for c in block:
            assert c["job"] == block[0]["job"]
            assert c["missing"] == ("limbs" in c["scene"])
            assert {k: v for k, v in c["scene"].items() if k != "limbs"} == block[0]["scene"]
            for key, sigma in NOISE.items():
                assert c["noise"].get(key, 0) == sigma * c["factor"]


def test_unobserved_cases_remain_in_the_denominator():
    raw = dict(missing=True, factor=10, events=45, writes=6, family="cable")
    result = summarize([raw | dict(outcome="unknown")])
    cell = result["cells"][-1]
    assert cell["count"] == 1 and cell["outcomes"] == {"unknown": 1}
    assert cell["measured"] == 0
    assert cell["max_com_error_m"] is None and cell["max_object_mass_error"] is None
    assert result["events"] == 45 and result["writes"] == 6
