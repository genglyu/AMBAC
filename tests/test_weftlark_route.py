"""Only validated routes can acquire a grant. Intermediate coasts retain their clocks."""

# ruff: noqa: E402
import gzip
import json
from contextlib import contextmanager

import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin import lab
from ambac.twin.__main__ import parser, run
from ambac.twin.condition import assemble
from ambac.twin.control import gate
from ambac.twin.control.platform import Supervision
from ambac.twin.control.route import assess_route

PURE = "--vehicle zaku --pure --goal 13 -8 3"
FOLLOW = "--pure --goal 17 -21 33 --next-goal 28 -12 28 --optimize-turn"
RETRY = "--reference-layout --vehicle zaku --length 48 --side .32 --turns 1 --gimbal 35 35 180 180"


def params(flags, path):
    return parser().parse_args([*flags.split(), "--output", str(path)])


def records(path, op):
    with gzip.open(path / "weftlark.jsonl.gz") as stream:
        next(stream)
        for line in stream:
            row = json.loads(line)
            if row["packet"]["event"]["op"] == op:
                yield row


def test_plan_and_lab_handle_missing_receiver_without_ungated_execution(monkeypatch, tmp_path):
    monkeypatch.setenv("WEFTLARK_REPLAY", str(tmp_path / "missing"))
    plan = run(params(PURE + " --plan-only", tmp_path))
    assert "weftlark" not in plan and plan["passed"]
    assert list(tmp_path.iterdir()) == [tmp_path / "forecast.json"]
    with pytest.raises(gate.ControlError, match="Missing Weftlark"):
        lab.solve(dict(mode="pure", layout="zaku", angles=[13, -8, 3]), root=tmp_path)
    assert not list(tmp_path.rglob("custom.npz"))
    failure = json.loads(next(tmp_path.rglob("failure.json")).read_text())
    assert failure["weftlark"]["writes"] == 0


def test_lab_trial_reports_the_same_grant_as_replay(tmp_path):
    info = lab.solve(dict(mode="pure", layout="zaku", angles=[13, -8, 3]), root=tmp_path)
    meta = info["meta"]
    report = gate.replay(tmp_path / meta["id"])
    assert report == meta["weftlark"]
    assert report["task"] == "route" and report["physical_outcome"] == "unknown"


@pytest.fixture(scope="module")
def follow(tmp_path_factory):
    folder = tmp_path_factory.mktemp("coasts")
    report = run(params(FOLLOW, folder))
    request = json.loads((folder / "request.json").read_text())
    return folder, report, request


def test_both_unpowered_windows_verified_including_resumption(follow):
    folder, report, request = follow
    check = gate.replay(folder)
    assert check == report["weftlark"] and check["outcome"] == "success"
    first, last = request["goal"]["holds"]
    a, b = (round(first[k] * 1e9) for k in ("start_s", "end_s"))
    assert b - a == 2_000_000_000
    assert last["end_s"] == pytest.approx(report["total_s"] + 2)
    observed = [int(row["packet"]["event"]["at_ns"]) for row in records(folder, "observe")]
    commits = [int(row["packet"]["event"]["at_ns"]) for row in records(folder, "commit")]
    assert len([t for t in observed if a <= t < b]) == 50
    assert not any(a <= t < b for t in commits)
    assert b in commits and a - 40_000_000 in commits
    assert len(commits) == check["writes"] == check["acknowledgements"]
    assert check["assessment"]["metrics"]["hold_1.samples"] == 1201


@pytest.mark.parametrize(
    "signal,reason",
    [("qvel", "constraints.hold_1.hold_rate_deg_s"), ("tau", "history.hold_1.unpowered")],
)
def test_bad_intermediate_stop_cannot_be_repaired_by_a_good_final_stop(follow, signal, reason):
    folder, report, request = follow
    with np.load(folder / "custom.npz") as data:
        z = dict(data)
    start = request["goal"]["holds"][0]["start_s"]
    index = round((start + 1) / report["step_s"])
    z[signal][index, 3] = 0.01
    result = assess_route(z, report, request, assemble("rx78").vehicle("native"))
    assert reason in result.failed
    assert result.metrics["hold_2.target_error_deg"] < 0.001


def test_obstructed_nozzle_replans_before_any_delegation(monkeypatch, tmp_path):
    original = gate.receiver
    attempts = []

    @contextmanager
    def count(program, run_id):
        attempts.append(run_id)
        with original(program, run_id) as exchange:
            yield exchange

    monkeypatch.setattr(gate, "receiver", count)
    report = run(params(RETRY, tmp_path))
    assert report["gimbal"]["retries"] and report["passed"]
    assert attempts == [report["weftlark"]["run"]]
    config = next(records(tmp_path, "configure"))["packet"]["event"]
    assert len(config["axes"]) > 32
    with np.load(tmp_path / "custom.npz") as trace:
        measured = trace["gimbal"]
    for row in records(tmp_path, "propose"):
        e = row["packet"]["event"]
        k = round(int(e["at_ns"]) * 1e-9 / report["step_s"])
        trace = np.asarray(row["data"]["directions_xyz"])
        np.testing.assert_array_equal(trace[::2], measured[k : k + len(trace[::2])])
        endpoints = [
            v
            for a, v in zip(config["axes"], e["values"], strict=True)
            if a["name"].startswith("gimbal.")
        ]
        np.testing.assert_array_equal(endpoints, np.rint(trace[-1].ravel() * 1e6))


def test_route_veto_never_restarts_or_exports_a_forecast_as_execution(tmp_path):
    policy = Supervision(barrier=lambda seq: "veto" if seq == 2 else None)
    with pytest.raises(gate.ControlError, match="vetoed") as stopped:
        run(params(PURE, tmp_path), supervision=policy)
    report = stopped.value.execution.summary
    assert report["writes"] == report["acknowledgements"] == 1
    assert report["outcome"] == "unknown"
    assert not list(tmp_path.iterdir())
