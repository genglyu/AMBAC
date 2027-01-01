"""The controller must select a single supported column before it sees the outcome."""

from copy import deepcopy

import numpy as np
import pytest

from ambac.twin.control.adaptive import common
from ambac.twin.control.adaptive.execution import adapt
from ambac.twin.control.adaptive.identify import InsufficientEvidence
from ambac.twin.control.adaptive.reconstruction import derive, measurements
from ambac.twin.control.gate import record_rejection, replay, runtime
from scripts.study.common_strategy import example


def table(outcomes):
    method = dict(choices=["a", "b"], conditions=[dict(name=str(i)) for i in range(len(outcomes))])
    rows = [
        dict(
            condition=str(i),
            candidate=name,
            outcome=value if isinstance(value, str) else "success",
            cost=value if isinstance(value, int) else None,
        )
        for i, pair in enumerate(outcomes)
        for name, value in zip(method["choices"], pair, strict=True)
    ]
    return common.rank(method, rows)


def test_mass_samples_follow_new_evidence_and_stay_within_calibration():
    def sample(kg, **record):
        return list(common.conditions(kg, None, record))

    assert [m for _, m, _ in sample(100, mass_optical_relative_sigma=0.1)] == [100, 90, 110]
    assert [m for _, m, _ in sample(100, review={"updated": True, "optical_sigma_kg": 5})] == [
        100,
        95,
        105,
    ]
    assert len(sample(common.MAX_MASS)) == 2
    assert len(list(common.conditions(0, ("hull", 0.8), {}))) == 2
    with pytest.raises(InsufficientEvidence):
        sample(100, mass_optical_relative_sigma=float("nan"))


@pytest.fixture
def readers():
    if not (runtime().parent / "examples/self_model").is_file():
        pytest.skip("Build the optional Weftlark self_model example")


def test_one_plan_per_world_is_insufficient_and_cost_is_worst_case(readers):
    # Each row has a solution. No single solution covers the whole history.
    assert table([(1, "failure"), ("failure", 1)])["answer"]["decision"] == "unknown"
    assert table([(1, "failure"), ("unknown", 1)])["selected"] is None
    assert table([("failure", "failure")])["answer"]["decision"] == "unknown"
    assert table([(1, 3), (4, 3)])["selected"] == "b"
    assert table([(1, 3), ("unknown", 3)])["selected"] == "b"


def test_acceleration_practice_separates_requested_from_repeatable_drift(readers):
    from viewer.orbit.learn_actions import select

    def trial(drift, grade, mesh=None):
        return dict(
            safe=True,
            outcome=grade,
            onset=1,
            t90=2,
            axial=1,
            gain6=4,
            cost=0.3,
            drift=drift,
            vector=[1, drift, 0],
            mesh=mesh,
        )

    rows = [trial(0.8, "failure"), trial(0.8, "failure", "cruise")]
    group = {"wait": dict(action={"sample": "track"}, rows=rows)}
    checks = {"cruise": {"collisions": {}}}
    result, reviews = select(group, checks)
    assert reviews["requested"]["selected"] is None
    assert result["task"] == "projected"
    with pytest.raises(ValueError, match="two independent"):
        select({"wait": dict(action={}, rows=rows[:1])}, checks)
    for change in (dict(outcome="unknown"), dict(safe=False), dict(vector=[1, 0, 0]), dict(drift=3)):
        altered = deepcopy(group)
        altered["wait"]["rows"][0].update(change)
        assert select(altered, checks)[0] is None
    rows[:] = [trial(0.1, "success"), trial(0.1, "success", "cruise")]
    assert select(group, checks)[0]["task"] == "requested"
    checks["cruise"]["collisions"] = {"shield/foot_l": [15, 17, 3]}
    assert select(group, checks)[0] is None


def test_invalid_grid_and_untrusted_hint_cannot_choose(monkeypatch):
    with pytest.raises(ValueError, match="Incomplete"):
        common.rank(dict(choices=["a"], conditions=[dict(name="missing")]), [])
    monkeypatch.setattr(common, "consult", lambda *a: dict(decision="common", action=0))
    with pytest.raises(common.ControlError, match="Invalid common"):
        table([("failure", "unknown")])


@pytest.fixture(scope="module")
def transfer():
    if not (runtime().parent / "examples/self_model").is_file():
        pytest.skip("Build the optional Weftlark self_model example")
    return adapt(
        example("replan"), example("replan.scene"), noise=example("noisy"), seed=1797, common=True
    )


def test_common_revision_rebuilds_from_sensor_channels_alone(transfer, tmp_path):
    run = transfer
    assert run.report["weftlark"]["outcome"] == "success"
    assert run.report["weftlark"]["physical_outcome"] == "unknown"
    assert run.report["weftlark"]["assessment"]["metrics"]["force_error_N"] < 5
    assert run.report["forecasts"] == 60
    initial = run.plan
    (revised,) = initial["replans"]
    assert revised["snapshot"]["previous"] != revised["packets"][0]["reply"]["query"]
    assert revised["method"]["conditions"] != initial["method"]["conditions"]
    for plan in (initial, revised):
        chosen = [r for r in plan["predictions"] if r["candidate"] == plan["selected"]]
        assert len(chosen) == 5 and all(r["outcome"] == "success" for r in chosen)
        assert all(0 < r["metrics"]["drive_power_frac"] <= 1 for r in chosen)
    rebuilt = derive(example("replan"), measurements(run.observations, run.feedback), common=True)
    assert rebuilt.selected == run.report["selected"]
    assert rebuilt.replans[0]["selected"] == revised["selected"]
    for plan, predictions in (
        (initial, rebuilt.predictions),
        (revised, rebuilt.replans[0]["predictions"]),
    ):
        for row in plan["predictions"]:
            assert predictions[row["candidate"] + "@" + row["condition"]] == {
                k: v for k, v in row.items() if k != "branch"
            }
    commands = [
        event["data"]["tau_Nm"]
        for event in run.execution.events
        if event["packet"]["event"]["op"] == "propose"
    ]
    np.testing.assert_array_equal(rebuilt.arrays["tau_Nm"], commands)
    run.save(tmp_path)
    assert replay(tmp_path)["writes"] == len(commands)


@pytest.mark.parametrize("tamper", ["remove", "stale", "swap", "replace"])
def test_reject_missing_or_mismatched_review(transfer, tamper):
    plan = deepcopy(transfer.plan)
    if tamper == "remove":
        plan["predictions"].pop()
    elif tamper == "stale":
        plan["snapshot"]["history_s"] += 0.04
    elif tamper == "swap":
        plan["predictions"][0], plan["predictions"][1] = plan["predictions"][1], plan["predictions"][0]
    else:
        plan["self_model"] = plan["replans"][0]["self_model"]
    with pytest.raises(ValueError):
        common.check(plan, common.binding())


def test_retrospective_review_expires(transfer):
    if not (runtime().parent / "examples/abstraction").is_file():
        pytest.skip("Build the optional Weftlark abstraction example")
    first = transfer.plan
    revised = first["replans"][0]
    assert common.inspect_grid(first, first["packets"][0]["query"])["groups"][0]["kind"] == "common"
    assert common.inspect_grid(first, revised["packets"][0]["query"]) == dict(state="stale", groups=[])


def test_shorter_optical_filter_needs_fresh_evidence_in_every_condition(readers, tmp_path):
    job = example("adapt")
    job["goal"]["relative_rotvec_deg"] = [18, 0, 0]
    run = adapt(job, example("rigid.scene"), common=True)
    assert run.plan["method"]["before_revision"]["answer"]["decision"] == "unknown"
    assert run.plan["selected"].endswith(".track10")
    assert len(run.plan["predictions"]) == 35
    assert run.report["weftlark"]["outcome"] == "success"
    assert (
        derive(job, measurements(run.observations, run.feedback), common=True).selected
        == run.plan["selected"]
    )
    run.save(tmp_path)
    assert replay(tmp_path)["outcome"] == "success"


def test_unresolved_grid_revokes_instead_of_falling_back(readers, tmp_path):
    job = example("adapt")
    job["state"]["vehicle"] = "zeong"
    with pytest.raises(InsufficientEvidence, match="No common") as error:
        adapt(job, example("optical_loss.scene"), common=True)
    refusal = error.value
    assert {r["outcome"] for r in refusal.trials} == {"unknown", "failure"}
    assert refusal.review["self_model"]["answer"]["decision"] == "unknown"
    assert refusal.execution.events[-1]["packet"]["event"]["op"] == "revoke"
    result = replay(record_rejection(tmp_path, refusal, job))
    assert result["outcome"] == "unknown" and result["writes"] == 6
