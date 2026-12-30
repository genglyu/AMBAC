"""Rehearse a library entry on a sensor fit; select before any real-plant rollout."""

from dataclasses import dataclass

import numpy as np

from ..coupled.command import Program
from ..economy.shoot import validate
from ..gate import digest
from .models import changed, revise
from .steering import Terminal, preview

ARMS = ("memory", "fitted", "guided", "fixed")


@dataclass
class Plan:
    mode: str
    estimate: object
    program: Program
    expected: np.ndarray
    residuals: list
    original: str

    def feedback(self):
        if self.mode not in ("fixed", "guided"):
            return None
        return Terminal(self.estimate, self.expected)

    def export(self):
        return dict(
            mode=self.mode,
            nominal_sha256=self.original,
            mass_kg=self.estimate.rig.mass,
            program=self.program.export(),
            forecast=self.expected.tolist(),
            shooting=self.residuals,
        )


def plan(base, fit, mode, commands):
    """The blind baseline reuses the unmodified program on the nominal calibration."""
    if mode not in ARMS:
        raise ValueError("Unregistered program")
    nominal = mode == "memory"
    fixed = mode == "fixed"
    if not nominal and (not fit or fit["kind"] not in ("light", "intact")):
        raise ValueError("Outside the supported mass family")
    belief = changed(base, 0 if nominal else fit["kg"])
    if not nominal and abs(belief.rig.mass - fit["mass"]) > 1e-6:
        raise ValueError("Inconsistent survey and nominal model")
    old = Program.read(commands)
    validate(base, old, fixed)
    if nominal:
        program, errors = old, []
    else:
        program, errors = revise(belief, old, fixed)
    predicted = preview(belief, program)
    goal = belief.request.target.as_quat(scalar_first=True)
    if max(abs(predicted[:4, -1] - goal)) > 1e-5 or max(abs(predicted[4:7, -1])) > 1e-5:
        raise ArithmeticError("Could not reproduce forecast")
    return Plan(mode, belief, program, predicted, errors, digest(commands))
