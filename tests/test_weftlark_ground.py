"""Ground contact and a moving handoff have their own Weftlark proof."""

# ruff: noqa: E402
import json

import mujoco as mj
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.control.gate import ControlError, EventStream, replay
from ambac.twin.control.ground import CourseExecution, assess_course, torque_values
from ambac.twin.control.packet import words
from ambac.twin.control.platform import Supervision
from ambac.twin.ms_course import WALL, course_record, read_course
from ambac.twin.ms_stride import EFFORT, vehicle
from ambac.twin.ms_walk import forward


def test_ground_plan_must_match_installed_model_and_equipment(tmp_path):
    plan = dict(x=[[0]], f=[[0]])
    path = tmp_path / "zaku-launcher-plan.json"
    for invalid in (
        plan,
        course_record("rx78-rifle", plan),
        course_record("zaku-launcher", plan) | dict(catalogue_sha256="0" * 64),
    ):
        path.write_text(json.dumps(invalid))
        with pytest.raises(ValueError):
            read_course("zaku-launcher", tmp_path)
    path.write_text(json.dumps(course_record("zaku-launcher", plan)))
    assert read_course("zaku-launcher", tmp_path) == plan
    with pytest.raises(ValueError, match="Unregistered"):
        read_course("zaku-rifle", tmp_path)


def short_reference(m):
    q = m.qpos0.copy()
    # The free root starts at the origin. Clear the floor for this
    # one-tick receiver test without relying on an archived running plan.
    q[2] += 12.0
    return dict(
        t=np.array([0.0, 13.48]),
        q=np.tile(q, (2, 1)),
        dq=np.zeros((2, m.nv)),
        tau=np.ones((2, m.nu)),
        forces=np.zeros((2, 3, 8)),
        com=np.zeros((2, 3)),
    )


def test_unauthorized_second_torque_never_steps_the_plant(monkeypatch, tmp_path):
    m = vehicle("rx78", 0.00025)
    ref = short_reference(m)
    stepped = []
    real_step = mj.mj_step2

    def step(model, d):
        stepped.append(d.ctrl.copy())
        return real_step(model, d)

    monkeypatch.setattr(mj, "mj_step2", step)
    policy = Supervision(barrier=lambda seq: "veto" if seq == 2 else None)
    run = CourseExecution(
        "rx78", m, ref, np.zeros((1, 20, 52)), servo=1.0, wall=WALL, supervision=policy
    )
    with pytest.raises(ControlError, match="vetoed") as stopped, run.run():
        forward(m, ref, np.arange(4) * m.opt.timestep, execution=run)
    j = stopped.value.execution
    assert isinstance(j.events, EventStream)
    assert j.summary["cause"] == "vetoed" and j.summary["outcome"] == "unknown"
    assert j.summary["writes"] == j.summary["acknowledgements"] == len(stepped) == 1
    rows = list(j.events)
    config = rows[0]["packet"]["event"]
    assert config["profile"] == "ambac.ground.v2" and len(config["axes"]) == 24
    assert len(config["inputs"]) == 60
    sample = next(row for row in rows if row["packet"]["event"]["op"] == "observe")
    values = dict(
        zip((a["name"] for a in config["inputs"]), sample["packet"]["event"]["values"], strict=True)
    )
    assert values["base.z"] == round(ref["q"][0, 2] * 1000)
    assert values["attitude.w"] == round(ref["q"][0, 3] * 1e9)
    assert rows[-1]["packet"]["event"]["op"] == "veto"
    command = next(row for row in rows if row["packet"]["event"]["op"] == "propose")
    assert command["packet"]["event"]["values"] == words(command["data"]) + torque_values(stepped[0])
    np.testing.assert_array_equal(command["data"]["tau_Nm"], stepped[0])
    j.save(tmp_path)
    assert replay(tmp_path) == j.summary
    j.events.close()
    assert j.events.file.closed


def test_effort_limit_rejected_before_motor_write():
    m = vehicle("rx78", 0.00025)
    ref = short_reference(m)
    ref["t"][-1] = 0.001
    ref["tau"][:] = EFFORT
    run = CourseExecution("rx78", m, ref, np.zeros((1, 20, 52)), servo=1.0, wall=WALL)
    with pytest.raises(ControlError, match="torque"), run.run():
        forward(m, ref, np.arange(5) * m.opt.timestep, execution=run)
    assert run.journal.summary["writes"] == 0


@pytest.fixture
def course_evidence():
    """Synthetic threshold cases for the assessor, no claim of completing a run."""
    return dict(
        duration_s=13.48,
        run=dict(avg_m_s=10),
        sprint=dict(avg_m_s=16),
        hurdle=dict(wall_gap_m=0.01, flight_s=1.8),
        min_margin_deg=0.1,
        self_contact=dict(passed=True),
        travel_m=150,
        impulse_error_m_s=0.02,
        torque=dict(ratio=0.98),
        rate=dict(ratio=0.98),
        passed=True,
        stances=[dict(foot="LR"[i % 2], support_BWs=0.4, other_BWs=0.05) for i in range(16)],
        mesh=dict(intersections=[]),
        equipment=dict(p95_deg=0.7, peak_deg=1.5),
    )


@pytest.mark.parametrize("segment", ["run", "sprint"])
def test_moving_exit_needs_both_speed_targets_and_support_history(segment, course_evidence):
    goal = dict(
        duration_s=13.48,
        run_m_s=10,
        sprint_m_s=16,
        tolerance_m_s=0.05,
        direction_feedback=False,
        check_mesh=False,
    )
    row = course_evidence
    assert assess_course(row, goal).report()["outcome"] == "success"
    row[segment]["avg_m_s"] = 0
    assert assess_course(row, goal).grades()["target"] == "fail"
    row[segment]["avg_m_s"] = goal[segment + "_m_s"]
    row["stances"][3]["other_BWs"] = 0.25
    assert assess_course(row, goal).grades()["history"] == "fail"


def test_loaded_course_needs_mesh_evidence_only_if_requested(course_evidence):
    goal = dict(
        duration_s=13.48,
        run_m_s=10,
        sprint_m_s=16,
        tolerance_m_s=0.2,
        direction_feedback=True,
        check_mesh=True,
    )
    row = course_evidence
    assert assess_course(row, goal).report()["outcome"] == "success"
    del row["mesh"]
    assert assess_course(row, goal).report()["outcome"] == "unknown"
    row["equipment"]["peak_deg"] = 3.0
    assert assess_course(row, goal).report()["outcome"] == "failure"
