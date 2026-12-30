"""Warm starts derived from commands verified on the very same task."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from ...authority import DIRECTIONS
from ...flight import PERIOD
from .command import Program, forward
from .correct import factors


@dataclass
class Seed:
    key: str
    index: int
    program: Program
    power: float
    time: np.ndarray
    orientation: np.ndarray
    rotation_rate: np.ndarray
    center: np.ndarray
    origin: np.ndarray

    @classmethod
    def prepare(cls, key, index, case, source, program):
        goal = Rotation.from_rotvec(DIRECTIONS[index] * np.pi / 6)
        if not (case[0].target.inv() * goal).magnitude() < 1e-10:
            raise ValueError("Different target")
        reading, z = forward(key, case, source, program, 24)
        # Initial guesses are sampled at 100 Hz, including the unpowered coast.
        return cls(
            key,
            index,
            program,
            reading["peak_power_kW"],
            z["t"][::24].copy(),
            z["qpos"][::24, 3:7].copy(),
            z["qvel"][::24, 3:6].copy(),
            z["com"][::24].copy(),
            case[1].x.q.copy(),
        )

    def fractions(self):
        return self.program.ticks / self.program.ticks.sum()

    def guess(self, key, index, blocks, power_kw):
        if (key, index, blocks) != (self.key, self.index, len(self.program.ticks)):
            raise ValueError("Cannot transfer a seed across machines, goals or block counts")
        if power_kw is None:
            return self.program.seconds
        return self.program.seconds * max(1, self.power / power_kw) ** (1 / 3) * 1.1

    def initialize(self, opti, seconds, rig, ids, q, v, a, throttle, states, shifts, free):
        p = self.program
        ratio = seconds / p.seconds
        knots = np.r_[0, np.cumsum(p.ticks)] * PERIOD
        if free:
            position, rate, _ = factors(p.ticks * PERIOD)
            opti.set_initial(q[:, 1:], self.origin[:, None] + p.ddq @ position[1:].T)
            opti.set_initial(v[:, 1:-1], p.ddq @ rate[1:-1].T / ratio)
            opti.set_initial(a[:, 1:-1], p.ddq[:, 1:-1] / ratio**2)
        if throttle is not None:
            opti.set_initial(throttle, p.levels[ids] / rig.caps[ids, None] / ratio**2)
        ref = np.column_stack(
            (
                self.orientation,
                self.rotation_rate / ratio,
                self.center - self.center[0],
                np.gradient(self.center, self.time, axis=0) / ratio,
            )
        )
        for z, shift in zip(states, shifts, strict=True):
            sample = knots[:-1] + shift * np.diff(knots)
            opti.set_initial(z, np.stack([np.interp(sample, self.time, x) for x in ref.T]))
