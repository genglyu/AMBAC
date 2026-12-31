"""The actual Weftlark receiver must authorize each interval before MuJoCo steps."""

# ruff: noqa: E402
import gzip
import json
from contextlib import contextmanager

import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin import ROOT
from ambac.twin.control import gate
from ambac.twin.control.packet import Motion, words
from ambac.twin.control.platform import Supervision
from ambac.twin.control.sensing import Inputs
from ambac.twin.controller import NoSolution, plan, solve
from ambac.twin.feedback_flight import InnerLoop, predict, rollout

# Select attainable forces on the registered ports. The RX-78 request
# follows the direction of its torque-balanced +Z support point.
PULSE = {
    "state": {"vehicle": "zeong"},
    "goal": {"velocity_m_s": [0.0, 0.0, 0.002]},
    "options": {"mode": "rcs", "vectoring": "off", "bounds": {"time_s": 12}},
}
SPIN = {"state": {"vehicle": "ball", "omega_body_deg_s": [0.1, 0, 0]}}
DRIFT = {
    "state": {"vehicle": "zeong", "velocity_m_s": [0.05, -0.04, 0.02]},
    "goal": {"velocity_m_s": [0.05, -0.04, 0.022]},
    "options": PULSE["options"],
}
JET = {
    "state": {"vehicle": "rx78"},
    "goal": {"velocity_m_s": [0.0023624438195625707, -2.889625908472366e-09, 0.009716936718915188]},
    "options": {"mode": "rcs", "vectoring": "off", "self_contact": "avoid", "search": "fast"},
}


def events(journal, op):
    return [row for row in journal.events if row["packet"]["event"]["op"] == op]


@pytest.fixture(scope="module")
def jet():
    return solve(JET)


def test_forecast_and_rejection_never_delegate(monkeypatch, tmp_path):
    monkeypatch.setenv("WEFTLARK_REPLAY", str(tmp_path / "missing"))
    assert "weftlark" not in plan(JET)
    assert predict({"state": {"vehicle": "ball"}}).execution is None
    with pytest.raises(NoSolution, match="momentum") as err:
        solve(dict(state=dict(vehicle="ball", velocity_m_s=[1, 0, 0]), options=dict(mode="ambac")))
    assert not hasattr(err.value, "execution")
    assert err.value.trials[0]["passed"] is False
    path = gate.record_rejection(tmp_path, err.value, JET)
    failure = json.loads((path / "failure.json").read_text())
    assert failure["weftlark"] is None and failure["trials"] == err.value.trials
    with pytest.raises(gate.ControlError, match="Missing Weftlark") as missing:
        solve(JET)
    assert not missing.value.execution.events
    assert missing.value.execution.summary["writes"] == 0


def test_one_real_gate_per_selected_trajectory(jet):
    j = jet.execution
    r = jet.report
    assert r["chosen"] == r["forecast"] and r["chosen"]["step_s"] == r["refined"]["step_s"] * 2
    assert j.manifest["request"] == r["request"] and j.manifest["model_sha256"]
    assert j.summary == r["weftlark"]
    assert j.summary["world"] == "simulation" and j.summary["physical_outcome"] == "unknown"
    assert (j.summary["phase"], j.summary["outcome"]) == ("closed", "success")
    assert j.summary["acknowledgements"] == j.summary["writes"] == 130
    assert len(events(j, "configure")) == len(events(j, "delegate")) == 1
    obs, proposals, commits, acks = (events(j, k) for k in ("observe", "propose", "commit", "ack"))
    dt = r["chosen"]["step_s"]
    stride = round(0.04 / dt)
    for i, (frame, p, c, a) in enumerate(zip(obs, proposals, commits, acks, strict=True)):
        e = p["packet"]["event"]
        write = c["reply"]["result"]["write"]
        assert e["values"][4:8] == words(p["data"])
        assert e["values"] == write["values"]
        assert e["seq"] == write["seq"] == a["packet"]["event"]["seq"] == i + 1
        assert e["sample"] == frame["packet"]["event"]["sample"]
        assert int(e["at_ns"]) == i * 40000000
        assert write["ends_ns"] == a["packet"]["event"]["at_ns"] == str((i + 1) * 40000000)
        assert a["reply"]["result"]["outcome"] == "unknown"
        assert len(p["data"]["q_rad"]) == 2 * stride + 1
        np.testing.assert_array_equal(
            jet.trajectory["u"][i * stride : (i + 1) * stride],
            np.tile(p["data"]["levels_N"], (stride, 1)),
        )
    finish, proof, verify, exit_row = j.events[-4:]
    assert [v["packet"]["event"]["op"] for v in j.events[-4:]] == ["finish", "effect", "verify", "exit"]
    assert (
        int(proof["packet"]["event"]["at_ns"]) - int(finish["packet"]["event"]["at_ns"]) == 2_000_000_000
    )
    assert proof["data"]["metrics"]["coast_samples"] == 1 + round(2 / dt)
    assert verify["reply"]["result"]["outcome"] == "success"
    assert exit_row["reply"]["result"]["phase"] == "closed"


def test_slew_only_grants_hinges():
    job = json.loads((ROOT / "examples/weftlark/turn_spline.json").read_text())
    s = solve(job)
    j = s.execution
    config = events(j, "configure")[0]["packet"]["event"]
    upper = events(j, "delegate")[0]["packet"]["event"]["upper"]
    assert config["v"] == "0.2" and config["profile"] == "ambac.body.v2"
    assert len(config["inputs"]) == 64 and len(config["axes"]) == 36
    assert upper[1:4] == [0, 0, 0]
    assert not any(upper[i] for i, a in enumerate(config["axes"]) if a["name"].startswith("valve."))
    assert j.summary["writes"] == 20 and j.summary["outcome"] == "success"
    assert not s.trajectory["u"].any()
    assert s.trajectory["tau"].any()
    assert all(not any(p["data"]["levels_N"]) for p in events(j, "propose"))
    # A compromised proposal cannot enable a single valve even if all
    # aggregate thrust fields are zero.
    with gate.receiver(gate.runtime(), j.manifest["run"]) as ask:
        for row in j.events[:4]:
            assert ask(row["packet"])["result"]["ok"]
        p = j.events[4]["packet"]
        values = p["event"]["values"].copy()
        values[-1] = 1
        rejected = ask(dict(p, event=dict(p["event"], values=values)))["result"]
        assert rejected["code"] == "out_of_scope" and rejected["write"] is None


def test_feedback_ignores_disabled_valves_and_respects_cruise():
    r = rollout(DRIFT, disable={0.08: ["chest_r"]})
    j = r.execution
    k = r.report["port_names"].index("chest_r")
    config = j.events[0]["packet"]["event"]
    names = [field["name"] for field in config["inputs"]]
    for row in events(j, "observe"):
        late = int(row["packet"]["event"]["sampled_ns"]) >= 80_000_000
        assert ("chest_r" in row["data"]["disabled"]) == late
        values = dict(zip(names, row["packet"]["event"]["values"], strict=True))
        assert values["enabled.chest_r"] == int(not late)
        for axis, speed in zip("xyz", row["data"]["velocity_m_s"], strict=True):
            assert values["velocity." + axis] == round(1e6 * speed)
    assert not r.series["u"][8:, k].any()
    assert r.report["next_state"]["ports"]["chest_r"] == 0
    assert j.summary["assessment"]["metrics"]["hold_speed_m_s"] < 1e-5
    assert np.linalg.norm(r.series["velocity"][-1]) > 0.05


def test_braking_prefix_shares_port_map_with_restricted_powered_stroke():
    # Brake 1 deg/s over two ticks into the registered -8 degree ready
    # angle. Initial spin balances shoulder momentum, with the capture
    # integrator's residual removed. The goal follows the reachable
    # torque-balanced force at that final attitude in world axes.
    state = dict(
        vehicle="rx78",
        joints={"shoulder_pitch_l": dict(rate_deg_s=1.0, angle_deg=-8.04)},
        omega_body_deg_s=[-0.008641370420937353, -0.011172756351399603, 0.12968435609944245],
    )
    goal = dict(
        attitude_wxyz=[
            0.9999999989634081,
            -3.0196817043977347e-6,
            -3.8991550341490185e-6,
            4.526435738132447e-5,
        ],
        velocity_m_s=[0.0023623680318712536, 2.6966000643728893e-7, 0.00971695514084923],
    )
    solution = solve(dict(JET, state=state, goal=goal))
    j = solution.execution
    selected = solution.report["chosen"]
    assert selected["blocked"] and selected["capture_s"] > 0
    config = events(j, "configure")[0]["packet"]["event"]
    names = [a["name"] for a in config["axes"]]
    assert not any("valve." + k in names for k in selected["blocked"])
    proposals = events(j, "propose")
    prefix = round(selected["capture_s"] / 0.04)
    assert prefix == 2
    assert all(len(p["packet"]["event"]["values"]) == len(names) for p in proposals)
    assert all(not any(p["data"]["levels_N"]) for p in proposals[:prefix])
    assert any(any(p["data"]["levels_N"]) for p in proposals[prefix:])
    assert j.summary["outcome"] == "success"


def test_independent_input_and_output_dimensions(jet):
    j = jet.execution
    configure, delegate, tick, observe, proposal = [row["packet"] for row in j.events[:5]]
    config = configure["event"]
    assert len(config["inputs"]) != len(config["axes"]) > 32
    assert len(config["inputs"]) == len(observe["event"]["values"])
    assert len(config["axes"]) == len(proposal["event"]["values"])
    ports = j.manifest["capability"]["port_names"]
    for row in events(j, "propose"):
        for axis, value in zip(config["axes"], row["packet"]["event"]["values"], strict=True):
            if axis["name"].startswith("valve."):
                k = ports.index(axis["name"].removeprefix("valve."))
                assert value == round(100 * row["data"]["levels_N"][k])
    with gate.receiver(gate.runtime(), j.manifest["run"]) as ask:
        for packet in (configure, delegate, tick):
            assert ask(packet)["result"]["ok"]
        short = dict(observe["event"], values=proposal["event"]["values"])
        assert ask(dict(observe, event=short))["result"]["code"] == "input_count"
        assert ask(observe)["result"]["ok"]
        long = dict(proposal["event"], values=observe["event"]["values"])
        assert ask(dict(proposal, event=long))["result"]["code"] == "axis_count"


def test_no_downgrade_or_retry_after_protocol_mismatch(monkeypatch):
    monkeypatch.setattr(gate, "PROTOCOL", "0.1")
    with pytest.raises(gate.ControlError, match="unsupported_version") as denied:
        rollout(PULSE)
    j = denied.value.execution
    assert len(j.events) == 1 and j.summary["writes"] == 0


def test_sensor_overflow_is_not_a_clipped_measurement():
    layout = Inputs.ground(["knee"])
    frame = np.zeros(len(layout.channels))
    frame[0] = 3.0
    with pytest.raises(gate.ControlError, match="range"):
        layout.read(frame)
    with pytest.raises(gate.ControlError, match="profile"):
        layout.read(frame[:-1])


def test_swivels_are_bound_to_granted_endpoint_and_next_observation():
    job = dict(
        state=dict(vehicle="rx78", omega_body_deg_s=[0.1, 0.0, 0.0]),
        options=dict(self_contact="allow"),
    )
    policy = Supervision(barrier=lambda seq: "veto" if seq == 3 else None)
    with pytest.raises(gate.ControlError, match="vetoed") as stopped:
        rollout(job, supervision=policy)
    j = stopped.value.execution
    assert j.summary["writes"] == 2
    config = j.events[0]["packet"]["event"]
    for write, obs in zip(events(j, "commit"), events(j, "observe")[1:], strict=True):
        actual = write["reply"]["result"]["write"]["values"]
        targets = [
            v for a, v in zip(config["axes"], actual, strict=True) if a["name"].startswith("gimbal.")
        ]
        sensed = [
            v
            for a, v in zip(config["inputs"], obs["packet"]["event"]["values"], strict=True)
            if a["name"].startswith("direction.")
        ]
        assert len(sensed) == 6 and sensed == targets


@pytest.mark.parametrize(
    "barrier,cause", [("veto", "vetoed"), ("revoke", "revoked"), ("reconnect", "reconnected")]
)
def test_second_proposal_cannot_reach_motors_after_barrier(monkeypatch, barrier, cause):
    times = []
    original = InnerLoop.advance

    def count_steps(self, d, dt):
        times.append(d.time)
        return original(self, d, dt)

    monkeypatch.setattr(InnerLoop, "advance", count_steps)
    policy = Supervision(barrier=lambda seq: barrier if seq == 2 else None)
    with pytest.raises(gate.ControlError, match=cause) as exc:
        rollout(PULSE, supervision=policy)
    j = exc.value.execution
    assert len(events(j, "propose")) == 2
    assert j.summary["writes"] == j.summary["acknowledgements"] == 1
    assert j.summary["cause"] == cause and j.summary["outcome"] == "unknown"
    assert times == pytest.approx([0, 0.01, 0.02, 0.03])
    assert not events(j, "effect") and not events(j, "exit")


def test_missing_state_freezes_writes_until_later_measurement():
    policy = Supervision(sample_available=lambda tick: tick != 1, advisor=lambda _: "reobserve")
    s = rollout(PULSE, supervision=policy)
    j = s.execution
    assert j.summary["help_requests"] == 1 and j.summary["outcome"] == "success"
    assert not s.series["u"][4:8].any() and not s.series["tau"][4:8].any()
    assert s.series["u"][:4].any() and s.series["u"][8:12].any()
    ops = [e["packet"]["event"]["op"] for e in j.events]
    i = ops.index("ask")
    assert ops[i : i + 7] == ["ask", "advise", "tick", "observe", "resume", "propose", "commit"]
    assert events(j, "advise")[0]["packet"]["source"] == "forecast"
    assert int(events(j, "resume")[0]["packet"]["event"]["at_ns"]) == 80_000_000


def test_unanswered_help_expires_and_interrupted_reference_needs_new_plan():
    policy = Supervision(sample_available=lambda tick: tick != 1)
    with pytest.raises(gate.ControlError, match="help_expired") as exc:
        rollout(PULSE, supervision=policy)
    j = exc.value.execution
    assert j.summary["writes"] == 1 and not events(j, "resume")
    assert j.events[-1]["packet"]["event"]["at_ns"] == "160000000"
    with pytest.raises(gate.ControlError, match="replanning") as exc:
        solve(JET, supervision=policy)
    j = exc.value.execution
    assert j.summary["cause"] == "revoked" and j.summary["writes"] == 1
    assert len(events(j, "delegate")) == 1


def test_already_at_goal_has_no_executed_task_verdict():
    r = rollout({"state": {"vehicle": "ball"}})
    assert r.report["passed"]
    assert r.execution.summary["assessment"]["outcome"] == "success"
    assert r.execution.summary["outcome"] == "unknown"
    assert not events(r.execution, "verify") and not events(r.execution, "commit")


def test_failed_coast_keeps_negative_evidence_after_ack(tmp_path):
    with pytest.raises(NoSolution, match="Release failed") as exc:
        rollout(SPIN, cut_at=0.04)
    j = exc.value.execution
    assert j.summary["writes"] == j.summary["acknowledgements"] == 1
    assert j.summary["outcome"] == "failure" and j.summary["phase"] == "closed"
    assert "constraints.hold_rate_deg_s" in j.summary["assessment"]["failed"]
    path = gate.record_rejection(tmp_path, exc.value, SPIN)
    assert gate.replay(path) == j.summary
    assert not (tmp_path / "solution.json").exists()


@pytest.mark.parametrize("fault", ["lost", "wrong_run", "changed_values", "wrong_type"])
def test_unconfirmed_write_is_isolated_without_retry(monkeypatch, fault):
    original = gate.receiver

    @contextmanager
    def faulty(program, run):
        with original(program, run) as actual:

            def exchange(p):
                reply = actual(p)
                if p["event"]["op"] == "commit":
                    if fault == "lost":
                        raise OSError("lost receiver result")
                    if fault == "wrong_run":
                        reply["run"] = "old"
                    if fault == "changed_values":
                        reply["result"]["write"]["values"][2] += 1
                    if fault == "wrong_type":
                        reply["result"]["write"]["seq"] = True
                return reply

            yield exchange

    monkeypatch.setattr(gate, "receiver", faulty)
    with pytest.raises(gate.ControlError) as exc:
        rollout(PULSE)
    j = exc.value.execution
    assert len(events(j, "commit")) == 1 and j.summary["uncertain"]
    assert not events(j, "ack") and not events(j, "verify") and not events(j, "veto")


def test_receiver_rejects_stale_cross_run_and_predicted_commands(jet):
    j = jet.execution
    configure, delegate, tick, observe, proposal, commit = [row["packet"] for row in j.events[:6]]
    with gate.receiver(gate.runtime(), j.manifest["run"]) as ask:
        assert ask(dict(configure, run="other"))["error"] == "wrong_run"
        assert ask(dict(configure, world="physical"))["error"] == "wrong_world"
        for packet in (configure, delegate, tick, observe):
            assert ask(packet)["result"]["ok"]
        assert ask(observe)["result"]["code"] == "sample_order"
        assert ask(dict(proposal, source="forecast"))["error"] == "wrong_source"
        assert ask(proposal)["result"]["ok"]
        expired = dict(commit, event=dict(commit["event"], at_ns=proposal["event"]["expires_ns"]))
        denied = ask(expired)["result"]
        assert not denied["ok"] and denied["write"] is None


def test_payload_is_a_frozen_snapshot(monkeypatch):
    frozen = []
    original = Motion.feedback

    def inspect(rig, cmd):
        motion = original(rig, cmd)
        frozen.append(motion)
        cmd.levels[:] = 1e9
        return motion

    monkeypatch.setattr(Motion, "feedback", staticmethod(inspect))
    with pytest.raises(gate.ControlError, match="vetoed"):
        rollout(PULSE, supervision=Supervision(barrier=lambda seq: "veto"))
    assert len(frozen) == 1 and frozen[0].levels.max() < 1e9
    with pytest.raises(ValueError):
        frozen[0].levels.setflags(write=True)


def test_replay_checks_payloads_and_linked_files(jet, tmp_path):
    jet.save(tmp_path)
    assert gate.replay(tmp_path) == jet.execution.summary
    path = tmp_path / "weftlark.jsonl.gz"
    with gzip.open(path, "rt") as file:
        rows = list(map(json.loads, file))
    proposal = next(r for r in rows[1:] if r["packet"]["event"]["op"] == "propose")
    proposal["data"]["levels_N"][0] += 1
    with gzip.open(path, "wb") as f:
        for row in rows:
            f.write(gate.encode(row) + b"\n")
    with pytest.raises(ValueError, match="checksum"):
        gate.replay(path)
    (tmp_path / "plant.xml").write_text("other")
    with pytest.raises(ValueError, match="plant.xml"):
        gate.replay(path)


def test_emergency_clock_retains_twenty_milliseconds():
    s = rollout(dict(PULSE, options=dict(PULSE["options"], emergency=True, control_ms=20)))
    j = s.execution
    assert j.manifest["tick_ns"] == 20_000_000
    assert len(events(j, "ack")) == s.report["ticks"]
    assert j.summary["writes"] * 0.02 == pytest.approx(s.report["cutoff_s"])
    assert events(j, "ack")[0]["packet"]["event"]["at_ns"] == "20000000"


def test_zero_budget_and_initial_equilibrium_allow_only_observation():
    s = rollout(dict(state=dict(vehicle="ball"), options=dict(bounds=dict(time_s=0))))
    j = s.execution
    assert j.manifest["command_ticks"] == 0
    assert events(j, "delegate")[0]["packet"]["event"]["upper"][0] == 0
    assert j.summary["writes"] == 0 and j.summary["outcome"] == "unknown"


def test_invalid_fault_schedule_never_opens_receiver(monkeypatch):
    monkeypatch.setenv("WEFTLARK_REPLAY", "/missing")
    with pytest.raises(ValueError, match="control tick"):
        rollout(PULSE, disable={0.012: ["chest_r"]})


def test_no_reuse_of_an_assessment_after_measurements_change(jet, tmp_path):
    from dataclasses import replace

    z = dict(jet.trajectory, qvel=jet.trajectory["qvel"].copy())
    z["qvel"][-4, 3] = 1.0
    with pytest.raises(ValueError, match="differs"):
        replace(jet, trajectory=z).save(tmp_path)
    assert not (tmp_path / "weftlark.jsonl.gz").exists()
