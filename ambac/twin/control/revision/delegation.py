"""Single-writer execution of the updated joint and valve program."""

from dataclasses import replace

import numpy as np

from ...common import HOLD, ISP
from ...flight import PERIOD
from ..economy.plant import HORIZON
from ..gate import ControlError, digest, series_digest
from ..packet import axes, capability, proposal
from ..sensing import Inputs
from ..session import NS, Session


class Revision(Session):
    """Store the estimate and sensor feedback, with no access to hidden mass."""

    def __init__(self, belief, program, *, mode, survey, supervision=None):
        rig = self.rig = belief.rig
        request = replace(belief.request, mode="auto").export()
        dt_ms = round(1000 * PERIOD)
        ticks = round(HORIZON / PERIOD)
        desc = capability(rig, request["state"]["vehicle"])
        names = desc["joint_names"]
        inputs = Inputs(
            None,
            ("attitude", "wxyz", "ppb", 1_000_000_000),
            ("omega", "xyz", "urad_s", 1_000_000),
            ("position", names, "urad", 1_000_000),
            ("rate", names, "urad_s", 1_000_000),
        )
        model = digest(
            [belief.request.craft.plant.xml, rig.m.body_mass.tolist(), rig.m.body_inertia.tolist(), desc]
        )
        binding = dict(
            profile="ambac.body.v2",
            skill="revision-" + mode,
            revision="1",
            mode="joint.valve.slice",
            criterion="ambac.revision.coast.v1",
            epoch=1,
            context=digest([model, request, program.export(), survey])[:32],
        )
        super().__init__(
            task="attitude",
            identity=binding,
            request=request,
            tick_ns=dt_ms * 1_000_000,
            ticks=ticks,
            profile=axes(rig, ticks, dt_ms, emergency=False),
            inputs=inputs,
            model_sha256=model,
            capability=desc,
            supervision=supervision,
            experiment=dict(program=program.export(), survey=survey, mode=mode),
            sensor="ideal.angles.rates.v1",
            verifier="measured.coast.rotors.v1",
            isp_s=ISP,
        )
        self.measurement = None

    def sense(self, angles, rates):
        if not self.available():
            raise ControlError("No fresh observation")
        if not np.isfinite(angles).all() or not np.isfinite(rates).all():
            raise ControlError("Nonfinite observation")
        values = self.inputs.read(angles[:4], rates[:3], angles[4:], rates[3:])
        lo, hi = self.rig.range
        ok = (
            abs(np.linalg.norm(angles[:4]) - 1) < 1e-6
            and np.all(angles[4:] >= lo - 1e-7)
            and np.all(angles[4:] <= hi + 1e-7)
            and np.all(abs(rates[3:]) <= self.rig.speed * 1.00001)
        )
        data = dict(
            attitude_wxyz=angles[:4].tolist(),
            omega_rad_s=rates[:3].tolist(),
            joint_rad=angles[4:].tolist(),
            joint_rad_s=rates[3:].tolist(),
        )
        self.record_sample(values, data, clear=bool(ok))
        self.measurement = rates[3:].copy()

    def dispatch(self, rig, motion):
        if rig is not self.rig or self.measurement is None:
            raise ControlError("Missing reading or changed actuator map")
        data = motion.export()
        values = proposal(motion, rig, self.measurement, PERIOD, self.writes + 1, data, False, ())
        self.measurement = None
        self.commit(values, data)
        return motion

    def verify(self, findings, z):
        if self.gate.state["cause"] != "finished" or self.gate.now != round(HORIZON * NS):
            raise ControlError("Unexpected cutoff barrier")
        self.gate.now += round(HOLD * NS)
        self.submit(findings, ready=findings.metrics["unpowered"])
        return self.summarize(series_sha256=series_digest(z))
