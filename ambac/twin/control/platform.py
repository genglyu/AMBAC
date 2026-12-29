"""Single-writer, lockstep execution on one freshly instantiated MuJoCo body."""

import hashlib
from contextlib import contextmanager
from dataclasses import dataclass
from typing import Callable

import mujoco as mj
import numpy as np

from ..common import ISP
from ..flight import HOLD
from .evidence import CRITERION, assess
from .gate import CLOCK, PROTOCOL, ControlError, Gate, digest, encode, series_digest
from .packet import Motion, axes, capability, proposal
from .sensing import Inputs, Observation

NS = 1_000_000_000


@dataclass(frozen=True)
class Supervision:
    """Optional platform policy. Callbacks receive no grant or writer handle.

    sample_available(tick) can withhold a sensor frame. For feedback control,
    a request can be answered with "reobserve" or left unanswered. A trajectory
    cannot be paused without a new plan. barrier(seq) may return a veto,
    revocation or reconnection between proposal and final write.
    """

    sample_available: Callable[[int], bool] | None = None
    advisor: Callable[[int], str | None] | None = None
    barrier: Callable[[int], str | None] | None = None
    receiver: str | None = None


class Session:
    """One grant for a new isolated body. The simulator is also the local clock."""

    def __init__(
        self,
        *,
        task,
        identity,
        request,
        tick_ns,
        ticks,
        profile,
        inputs,
        model_sha256,
        capability,
        supervision,
        experiment,
        sensor,
        verifier,
        **metadata,
    ):
        if not 0 <= ticks <= 2**31 - 1:
            raise ControlError("Invalid execution duration")
        self.policy = supervision or Supervision()
        self.task = task
        self.identity = identity
        self.request = request
        self.goal = digest(request["goal"])[:32]
        self.tick_ns = tick_ns
        # A grant needs at least one clock period. A sub-period budget
        # permits an initial observation only. No slice can be proposed.
        self.ticks = ticks
        self.deadline = max(ticks, 1) * tick_ns + 1
        self.axes = profile
        self.inputs = inputs
        self.upper = [a["max"] for a in profile]
        self.gate = Gate(
            dict(
                protocol=PROTOCOL,
                task=task,
                engine="MuJoCo",
                engine_version=mj.__version__,
                model_sha256=model_sha256,
                request=request,
                binding=identity,
                capability=capability,
                experiment=experiment,
                goal=self.goal,
                seed=None,
                clock=CLOCK,
                error_ns=0,
                tick_ns=tick_ns,
                command_ticks=ticks,
                sensor=sensor,
                verifier=verifier,
                **metadata,
            ),
            stream=ticks > 4096,
        )
        self.journal = self.gate.journal
        self.writes = self.acks = self.sample = self.requests = 0
        self.pending_end = None
        self.assessment = None
        self.fresh = False

    @contextmanager
    def run(self):
        gate = self.gate
        try:
            with gate.connected(self.policy.receiver):
                self.delegate()
                try:
                    yield self
                    if not self.assessment or gate.state["phase"] != "closed":
                        raise ControlError("Execution ended without an exit proof")
                except Exception:
                    if not gate.uncertain and gate.state["phase"] in ("running", "review", "waiting"):
                        gate.send("veto", active=True)
                    raise
        except Exception as exc:
            self.summarize(error=str(exc))
            exc.execution = self.journal
            raise

    def delegate(self):
        profile = self.axes
        self.gate.send(
            "configure",
            **self.identity,
            floor=0,
            frame="world.body.joints",
            clock=CLOCK,
            tick_ns=str(self.tick_ns),
            ttl_ns=str(2 * self.tick_ns),
            inputs=self.inputs.channels,
            axes=profile,
        )
        self.gate.send(
            "delegate",
            **self.identity,
            goal=self.goal,
            deadline_ns=str(self.deadline),
            lower=[a["min"] for a in profile],
            upper=self.upper,
        )

    def summarize(self, **extra):
        state = self.gate.state or {}
        self.journal.summary = dict(
            **self.gate.scope,
            protocol=PROTOCOL,
            skill=self.identity["skill"],
            task=self.task,
            generation=state.get("generation"),
            phase=state.get("phase"),
            cause=state.get("cause"),
            outcome=state.get("outcome", "unknown"),
            events=len(self.journal.events),
            writes=self.writes,
            acknowledgements=self.acks,
            help_requests=self.requests,
            samples=self.sample,
            uncertain=self.gate.uncertain,
            physical_outcome="unknown",
            assessment=self.assessment,
            **extra,
        )
        return self.journal.summary

    def boundary(self, elapsed_s):
        """Accepted simulation time, never hypothesized progress from a candidate."""
        gate = self.gate
        now = round(elapsed_s * NS / self.tick_ns) * self.tick_ns
        if abs(now - elapsed_s * NS) > 100 or now < gate.now:
            raise ControlError("Unexpected control clock")
        self.fresh = False
        gate.now = now
        if self.pending_end is not None:
            if now != self.pending_end:
                raise ControlError("Write was not integrated for exactly one tick")
            gate.send("ack", seq=self.writes)
            self.acks += 1
            self.pending_end = None
        gate.send("tick")
        if gate.state["phase"] == "retiring":
            raise ControlError(gate.state["cause"])

    def available(self, *, feedback=False):
        gate = self.gate
        policy = self.policy
        tick = gate.now // self.tick_ns
        if policy.sample_available and not policy.sample_available(tick):
            if gate.state["phase"] == "running":
                self.requests += 1
                gate.send(
                    "ask",
                    reason="missing_sample",
                    request=self.requests,
                    until_ns=str(min(self.deadline, gate.now + 3 * self.tick_ns)),
                )
                if not feedback:
                    gate.send("revoke")
                    raise ControlError("Interrupted reference requires replanning")
                if policy.advisor and policy.advisor(self.requests) == "reobserve":
                    gate.send(
                        "advise",
                        request=self.requests,
                        hint="reobserve",
                        goal=self.goal,
                        context=self.identity["context"],
                    )
            return False
        if gate.state["phase"] == "waiting":
            return False
        return True

    def record_sample(self, values, data, *, clear):
        gate = self.gate
        self.sample += 1
        gate.send(
            "observe",
            sample=self.sample,
            values=values,
            clear=clear,
            data=data,
        )
        if not clear:
            raise ControlError("Observation outside body limits")
        if gate.state["phase"] == "review":
            gate.send("resume", request=self.requests, sample=self.sample)
        self.fresh = True

    def commit(self, values, data):
        gate = self.gate
        if not self.fresh or self.pending_end is not None:
            raise ControlError("Missing fresh state or outstanding write")
        if gate.now + self.tick_ns > self.ticks * self.tick_ns:
            raise ControlError("Cannot fit another full control interval")
        self.fresh = False
        seq = self.writes + 1
        gate.send(
            "propose",
            seq=seq,
            sample=self.sample,
            values=values,
            data=data,
            expires_ns=str(min(self.deadline, gate.now + 2 * self.tick_ns)),
        )
        if self.policy.barrier:
            op = self.policy.barrier(seq)
            if op is not None:
                if op not in ("veto", "reconnect", "revoke"):
                    raise ControlError("Unknown platform barrier")
                fields = {"veto": dict(active=True), "reconnect": dict(epoch=2), "revoke": {}}[op]
                gate.send(op, **fields)
                raise ControlError(gate.state["cause"])
        write = gate.send("commit", seq=seq)
        end = gate.now + self.tick_ns
        if gate.state["phase"] != "running" or encode(write) != encode(
            dict(seq=seq, ends_ns=str(end), values=values)
        ):
            gate.uncertain = True
            raise ControlError("Mismatched committed actuator program")
        self.pending_end = end
        self.writes = seq

    def finish(self):
        if self.pending_end is not None:
            raise ControlError("Cannot finish during a write")
        self.gate.send("finish")

    def submit(self, findings, *, ready):
        gate = self.gate
        exited = ready and self.pending_end is None and self.acks == self.writes
        self.assessment = findings.report()
        gate.send("effect", proof=1, exited=exited, data=self.assessment)
        if self.writes:
            gate.send(
                "verify",
                proof=1,
                criterion=self.identity["criterion"],
                goal=self.goal,
                **findings.grades(),
            )
        if exited:
            gate.send("exit", proof=1)


class FlightSession(Session):
    """A whole-body skill with one ordered actuator map for the entire grant."""

    def __init__(
        self,
        rig,
        request,
        skill,
        duration,
        *,
        task,
        criterion,
        verifier,
        model_sha256,
        supervision,
        experiment,
    ):
        options = request["options"]
        control_ms = options.get("control_ms", 40)
        tick_ns = control_ms * 1_000_000
        ticks = int(np.floor(duration * NS / tick_ns + 1e-8))
        self.cruise = np.asarray(request["goal"]["velocity_m_s"])
        self.contact = options["self_contact"] == "allow"
        self.emergency = options["emergency"]
        self.rig = rig
        self.passive = skill.startswith("ambac-") or options["mode"] == "ambac"
        body = capability(rig, request["state"]["vehicle"])
        identity = dict(
            profile="ambac.body.v2",
            skill=skill,
            revision="1",
            mode="joint.valve.slice",
            criterion=criterion,
            epoch=1,
            context=digest([model_sha256, body, request])[:32],
        )
        super().__init__(
            task=task,
            identity=identity,
            request=request,
            tick_ns=tick_ns,
            ticks=ticks,
            profile=axes(rig, max(1, ticks), control_ms, emergency=self.emergency),
            inputs=Inputs.flight(body),
            model_sha256=model_sha256,
            capability=body,
            supervision=supervision,
            experiment=experiment,
            sensor="ideal.body.v2",
            verifier=verifier,
            isp_s=ISP,
        )
        if self.passive:
            self.upper[1:4] = [0, 0, 0]
            for i, axis in enumerate(self.axes):
                if axis["name"].startswith("valve."):
                    self.upper[i] = 0
        if not ticks:
            self.upper[0] = 0
        self.measurement = None

    def observe(self, d, *, disabled=(), touches=(), feedback=False):
        if not self.available(feedback=feedback):
            return None
        frame = self.measurement = Observation.read(d, disabled=disabled, touches=touches)
        data = frame.export(self.gate.now / NS, self.cruise)
        available = [
            int(ok and name not in frame.disabled)
            for name, ok in zip(self.rig.names, self.rig.usable, strict=True)
        ]
        directions = []
        if drive := self.rig.swivel:
            directions = drive.directions(drive.end).ravel().tolist()
        elif self.rig.steering is not None:
            directions = self.rig.steering_axes.ravel().tolist()
        if directions:
            data["steering_directions"] = directions
        values = self.inputs.read(
            frame.attitude,
            frame.omega,
            data["com_m"],
            data["velocity_m_s"],
            frame.q,
            frame.dq,
            [len(frame.touches)],
            available,
            directions,
        )
        self.record_sample(
            values, data, clear=frame.clear(self.rig, contact=self.contact, emergency=self.emergency)
        )
        return frame

    def dispatch(self, rig, motion: Motion, *, passive=False):
        seq = self.writes + 1
        if rig is not self.rig:
            raise ControlError("Actuator map changed during a grant")
        if self.measurement is None or self.pending_end is not None:
            raise ControlError("Missing fresh state or outstanding write")
        data = motion.export()
        values = proposal(
            motion,
            rig,
            self.measurement.dq,
            self.tick_ns / NS,
            seq,
            data,
            passive or self.passive,
            self.measurement.disabled,
        )
        self.measurement = None
        self.commit(values, data)
        return motion


class Execution(FlightSession):
    """State-based control and its two-second unpowered exit check."""

    def __init__(self, req, rig, skill, duration, *, supervision=None, **experiment):
        super().__init__(
            rig,
            req.export(),
            skill,
            duration,
            task="attitude",
            criterion=CRITERION,
            verifier="ideal.coast.v1",
            model_sha256=hashlib.sha256(req.craft.plant.xml.encode()).hexdigest(),
            supervision=supervision,
            experiment=experiment,
        )

    def verify(self, z, metrics, *, capture_step_s=0.0):
        gate = self.gate
        if gate.state["cause"] != "finished" or abs(gate.now / NS - metrics["time_s"]) > 1e-8:
            raise ControlError("Missing cutoff barrier")
        findings = assess(z, self.request, metrics, self.rig, capture_step_s=capture_step_s)
        self.gate.now += round(HOLD * NS)
        self.submit(findings, ready=findings.metrics["unpowered"])
        if findings.failed or gate.state["phase"] != "closed":
            raise ControlError(f"Coast verification failed: {findings.failed}")
        return self.summarize(series_sha256=series_digest(z))

    def failed_coast(self, series, cutoff, step, **metrics):
        """Handle native rejection before export, with translation relative to cruise."""
        request = dict(self.request, goal=dict(self.request["goal"], velocity_m_s=[0.0, 0.0, 0.0]))
        metrics.update(time_s=cutoff, step_s=step)
        findings = assess(series, request, metrics, self.rig)
        if not findings.failed:
            findings.require("history", "native_verification", False)
        self.gate.now += round(HOLD * NS)
        self.submit(findings, ready=findings.metrics["unpowered"])
