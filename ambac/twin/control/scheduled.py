"""Delegate a finite joint/valve schedule on the nominal, stationary 30-degree benchmark.

The optimizer owns no grant. Preflight derives two numerical forecasts from the
actual command, then a new MuJoCo run has to reproduce the finer one under the
same authority and coast checks as the state solver. This interface is purposely
limited to the calibrated five-body fixture. It is not a recovery policy.
"""

from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation

from ..authority import DIRECTIONS
from ..design_data import ORDER
from ..flight import flight
from ..ms_comparison import ASSETS, load_case
from .coupled.command import Program, Reference, verify
from .gate import ControlError, Journal, series_digest
from .platform import Execution

MODES = {"jets": "rcs", "limbs": "ambac", "both": "auto"}


@dataclass
class Result:
    series: dict
    journal: Journal


def identical(execution, z, metrics, reference):
    """Reuse geometry and load audits only on exact reproduction of every series."""
    if series_digest(z) != reference:
        raise ControlError("Trajectory changed after delegation, new physical checks required")
    execution.verify(z, metrics)
    return Result(z, execution.journal)


def target(axis):
    if type(axis) is not int or not 0 <= axis < len(DIRECTIONS):
        raise ValueError("Invalid benchmark axis")
    return Rotation.from_rotvec(DIRECTIONS[axis] * np.pi / 6)


def execute(key, axis, mode, commands, *, power_kw=None, supervision=None):
    """Start from a new plant. No retries, alternate modes or cached permissions."""
    if key not in ORDER or mode not in MODES:
        raise ValueError("Unknown vehicle or actuation set")
    if power_kw is not None and (type(power_kw) not in (float, int) or not 0 < power_kw < np.inf):
        raise ValueError("Invalid positive joint power limit")
    goal = target(axis)
    p = Program.read(commands)
    model = load_case(ASSETS, key, 0, target=goal)
    p.validate(model[2].rig, mode)
    if (mode != "limbs") != bool(p.levels.any()) or (mode != "jets") != bool(p.ddq.any()):
        raise ValueError("Label must identify the actuators actually used")
    forecast, checked = verify(key, model, mode, p, power_kw=power_kw)
    reference = series_digest(checked)
    req, checkpoint, candidate = load_case(ASSETS, key, 0, target=goal)
    req = replace(req, mode=MODES[mode])
    rig = candidate.rig
    p.validate(rig, mode)
    motion = Reference(p, checkpoint, goal)
    execution = Execution(
        req,
        rig,
        "scheduled-" + mode,
        p.seconds,
        supervision=supervision,
        axis=axis,
        power_kw=power_kw,
        proposal=p.export(),
        forecast=forecast,
        reference_sha256=reference,
    )
    with execution.run():
        z, s = flight(
            rig,
            motion,
            p.seconds,
            resolution=24,
            settle=0,
            preload=checkpoint.x.load,
            passive=mode == "limbs",
            allocator=motion.allocate,
            execution=execution,
        )
        if (mode != "limbs" and motion.cursor != execution.ticks) or not s["hold_pass"]:
            raise ControlError("Incomplete commanded program or failed coast")
        return identical(execution, z, dict(s, time_s=p.seconds), reference)
