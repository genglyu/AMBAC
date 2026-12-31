"""Search may change the template, never the objective, motor lease or measurements."""

from types import SimpleNamespace

import numpy as np
import pytest

from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.adaptive.body import calibrated
from ambac.twin.control.adaptive.neighbour import ADDITIONAL, neighbours
from ambac.twin.control.adaptive.path import PathBook
from ambac.twin.control.adaptive.reconstruction import derive, load_channels
from ambac.twin.control.gate import replay
from ambac.twin.controller import adapt
from scripts.conference.optical import STROKES
from scripts.conference.recovery import guide, tasks
from scripts.study.adaptive_reconstruction import check_commands


@pytest.mark.skipif(
    not STROKES.is_file(), reason="Requires the original pre-installation practice records"
)
def test_failed_template_yields_a_new_start_on_original_task(tmp_path):
    task = next(t for t in tasks("retry") if t["case"] == 70 and t["step_us"] == 5000)
    adviser = guide("neighbours")
    trial = adapt(
        task["request"], task["scene"], seed=task["seed"], noise=task["noise"], adviser=adviser
    )
    path = tmp_path / "trial"
    trial.save(path)
    report = trial.report
    job, raw = load_channels(path)
    rebuilt = derive(job, raw, adviser=adviser)
    lookups = report["adviser"]["lookups"]
    assert rebuilt.adviser == report["adviser"]
    assert [r["direction"] for r in lookups] == [12, 9]
    assert lookups[0]["skipped"] == "outside_grant"
    assert lookups[1]["reviews"][0]["candidate"] == rebuilt.selected
    target = job["goal"]["relative_rotvec_deg"]
    np.testing.assert_allclose(target, task["request"]["goal"]["relative_rotvec_deg"])
    assert int(np.argmax(DIRECTIONS @ target)) == 12
    proof = replay(path)
    assert proof == report["weftlark"]
    assert proof["outcome"] == "success" and proof["physical_outcome"] == "unknown"
    metrics = proof["assessment"]["metrics"]
    assert metrics["target_error_deg"] < 0.001
    assert metrics["cutoff_s"] == pytest.approx(43.96)
    assert check_commands(rebuilt, path / "weftlark.jsonl.gz", proof["run"]) == proof["writes"]


def test_neighbours_match_remaining_joint_order_and_missing_side(shape_files):
    book = PathBook.read(shape_files[0], strokes=shape_files[1])
    body = calibrated("ball", ("left_arm",))
    estimate = SimpleNamespace(record={"missing": ["left_arm"]}, body=body)
    turn = [0.8, -0.2, 0.25]
    expected = list(np.argsort(-(DIRECTIONS @ turn), kind="stable"))[1:5]
    assert len(expected) == ADDITIONAL
    assert neighbours(book.strokes, estimate, turn) == expected
    assert neighbours((), estimate, turn) == []
    estimate.record["missing"] = ["right_arm"]
    assert neighbours(book.strokes, estimate, turn) == []
    estimate.record["missing"] = ["left_arm"]
    body.names.reverse()
    assert neighbours(book.strokes, estimate, turn) == []
