"""Shared whole-body flight control on one freshly instantiated MuJoCo plant."""

import hashlib

import numpy as np

from ..common import HOLD, ISP
from .evidence import CRITERION, assess
from .gate import ControlError, digest, series_digest
from .packet import Motion, axes, capability, proposal
from .sensing import Inputs, Observation
from .session import NS, Session
from .session import Supervision as Supervision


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
