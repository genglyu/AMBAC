"""The fixed-step articulated servo and its measured, unpowered handoffs."""

import json

import numpy as np
import pytest

from ambac.mission import Mission, Options
from ambac.origin_turn import solve
from ambac.spatial_export import orientation
from ambac.twin import ROOT
from ambac.twin.control.articulated import assess_turn, execute
from ambac.twin.control.gate import ControlError, replay
from ambac.twin.control.session import Supervision

pytestmark = pytest.mark.skipif(
    not (ROOT / "models/spatial.npz").exists(), reason="Retired 12/16-axis experiment"
)


@pytest.fixture(scope="module")
def selected():
    mission = Mission(orientation([17, -21, 33]), options=Options(refine=0))
    return mission, mission.run("turn", 800, 0.55)


def test_commit_precedes_each_integrated_rk4_step(selected, tmp_path):
    mission, preview = selected
    run, session = execute(mission, preview, 800, 0.55)
    for k in preview.data:
        np.testing.assert_array_equal(preview.data[k], run.data[k])
    s = run.stats["weftlark"]
    assert s["writes"] == s["acknowledgements"] == len(run.data["t"]) - 1
    assert s["assessment"]["metrics"]["hold_samples"] == 21
    assert s["outcome"] == "success" and s["physical_outcome"] == "unknown"
    session.save(tmp_path, run)
    assert replay(tmp_path) == s
    run.data["hold"][10, run.data["qpos"].shape[1] + 4] = 0.01
    findings = assess_turn(run, session.request)
    assert findings.grades()["target"] == "pass"
    assert "constraints.hold_omega_deg_s" in findings.failed


def test_rejected_second_step_does_not_select_another_candidate(selected):
    mission, preview = selected
    barrier = Supervision(barrier=lambda seq: "revoke" if seq == 2 else None)
    with pytest.raises(ControlError, match="revoked") as stopped:
        execute(mission, preview, 800, 0.55, supervision=barrier)
    s = stopped.value.execution.summary
    assert s["writes"] == s["acknowledgements"] == 1
    assert s["outcome"] == "unknown" and s["cause"] == "revoked"


def test_origin_remeasures_and_redelegates_at_coast_end(tmp_path):
    trials = list(
        solve(dict(refine=4), [[17, -21, 33], [28, -12, 28]], steps=800, fast=True, archive=tmp_path)
    )
    (_, first, _), (_, second, _) = trials
    one = first.stats["weftlark"]
    two = second.stats["weftlark"]
    assert one["run"] != two["run"]
    folder = tmp_path / second.plan.name
    initial = json.loads((folder / "request.json").read_text())["state"]
    assert initial["previous_run"] == one["run"]
    np.testing.assert_array_equal(first.data["hold"][-1, 1:], np.r_[initial["qpos"], initial["qvel"]])
    np.testing.assert_array_equal(second.data["qvel"][0], initial["qvel"])
    assert replay(folder)["outcome"] == "success"
