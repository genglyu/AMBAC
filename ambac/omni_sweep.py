"""Thrust during reactionless changes of shape using a time-varying allocation.

Each valve vector is held over one whole 10 ms tick. The reference wrench
averages the changing directions and moments within that tick. MuJoCo always
applies forces in the actual, continuously turning local directions.
"""

import numpy as np

from .omni import Flight, check_levels
from .omni_map import GUARD, make, stance
from .soles import HOME
from .verniers import Geometry, lengths, unit

TICK = 0.01
SUB = 4


def relative_speed(rig, rates):
    """Per cone/cover upper bounds for material speed in the nozzle frame.

    Hinges sharing a center have zero offsets. Only hinges separating the two
    bodies contribute. Each hinge lever is bounded by the length of the chain
    to the cover center plus its enclosing sphere radius. Common motion cancels.
    """
    m = rig.m
    if np.any(m.jnt_pos):
        raise ValueError("Expected centered hinges")
    paths = np.eye(m.nbody, dtype=bool)
    for body in range(1, m.nbody):
        paths[body] |= paths[m.body_parentid[body]]
    # Distance between link origins is at most the path length in the tree.
    dist = np.logical_xor(paths[:, None, :], paths[None, :, :]) @ lengths(m.body_pos)
    g = m.geom_bodyid
    h = m.jnt_bodyid[1:]
    lever = dist[h[:, None], g[None, :]] + lengths(m.geom_pos) + m.geom_rbound
    split = paths[rig.bank.bodies][:, None, h] ^ paths[g][None, :, h]
    return np.sum(split * (lever.T * rates), axis=-1)


class Sweep:
    def __init__(self, rig, supply, prep, T, n, dist, brake, *, resolution=1):
        self.ticks = round(T / TICK)
        self.steps = 8 * resolution
        dense = prep.trajectory(self.ticks * SUB * 2, T)
        self.rates = abs(dense[1]).max(0) + 0.006
        # Require enough gap to cover the whole subinterval, plus an angle
        # error budget for imperfect joint tracking, with 10 mm left over.
        self.speed = relative_speed(rig, self.rates)
        self.extra = GUARD + self.speed * (TICK / (2 * SUB) + 3.0e-5)
        commands = []
        forces = []
        self.log = []
        self.gap = np.inf
        for k, configs in enumerate(dense[0, 1::2].reshape(self.ticks, SUB, -1)):
            group = [rig.geometry(q, extra=self.extra) for q in configs]
            g = Geometry(
                np.mean([a.force for a in group], 0),
                np.mean([a.moment for a in group], 0),
                np.mean([a.holding for a in group], 0),
                None,
                None,
                np.min([a.clearance for a in group], 0),
                rig.bank,
            )
            lp = g.allocator(supply)
            f, _ = lp.radial(n)
            u = check_levels(g, supply, lp.solve(np.r_[n * f, np.zeros(3)]))
            on = u > 1.0e-9
            if on.any():
                self.gap = min(self.gap, g.clearance[on].min() + GUARD)
            forces.append(f)
            commands.append(u)
            self.log.append(
                dict(
                    start_s=TICK * k,
                    clear=g.clear.tolist(),
                    kN=f,
                    gap_m=g.clearance[on].min() + GUARD if on.any() else None,
                )
            )
        acc = np.array(forces) * (1.0e3 / rig.mass)
        v = acc.sum() * TICK
        x = TICK * acc @ (T - (np.arange(self.ticks) + 0.5) * TICK)
        # Leave enough room even for short displacements to stop after unfolding.
        self.scale = 1.0
        if x + v * v / (2 * brake) > 0.995 * dist:
            self.scale = 2 * 0.995 * dist / (x + np.sqrt(x * x + 2 * 0.995 * dist * v * v / brake))
        self.levels = np.array(commands) * self.scale
        for entry, u in zip(self.log, self.levels, strict=True):
            entry["kN"] *= self.scale
            entry["levels"] = u.tolist()
        self.zero = np.zeros_like(self.levels[0])

    def command(self, m, d, step):
        j = step // self.steps
        return self.zero if j == self.ticks else self.levels[j]

    def verify(self, run, levels, stage_rates):
        expected = np.vstack([self.levels.repeat(self.steps, axis=0), self.zero])
        if np.max(abs(expected - levels)) > 1.0e-8:
            raise AssertionError("Inconsistent held valve command")
        if np.max(stage_rates - self.rates) > 0 or run.stats["tracking_error_deg"] > 1.0e-5:
            raise AssertionError("Swept plume bounds exceeded")
        return self.gap


def unfold(name="side", vector=(0.0, -0.2, 0.0), *, resolution=1):
    rig, supply = make("arm")
    q, prep = stance(rig, name)
    if prep is None:
        raise ValueError("This pose cannot unfold from rest")
    flight = Flight(rig, supply, HOME, resolution=resolution)
    delta = np.asarray(vector, float)
    dist = lengths(delta)
    n = unit(delta)
    lp = rig.geometry(q, extra=GUARD).allocator(supply)
    f = lp.radial(n)[0]
    b = lp.radial(-n)[0]
    acc = f * 1.0e3 / rig.mass
    brake = b * 1.0e3 / rig.mass
    T = np.ceil(prep.timing()["seconds"] * 1.04 / TICK) * TICK
    law = Sweep(rig, supply, prep, T, n, dist, brake, resolution=resolution)
    flight.phase("unfold", T, curve=prep.trajectory, law=law, steps=law.steps * law.ticks)
    # Start braking from the measured post-deployment state of this same run.
    prior = flight.stages[-1]
    speed = n @ prior["end_velocity"]
    moved = n @ prior["end_position"]
    peak = np.sqrt((2 * (dist - moved) + speed * speed / acc) / (1.0 / acc + 1.0 / brake))
    if not peak >= speed:
        raise ValueError("No stopping distance left")
    a = lp.solve(np.r_[f * n, np.zeros(3)])
    c = lp.solve(np.r_[-b * n, np.zeros(3)])
    flight.phase("push", (peak - speed) / acc, levels=a)
    flight.phase("brake", peak / brake, levels=c)
    flight.finish(flight.start, delta)
    active = np.flatnonzero(law.levels[:, -2] > 1.0e-8)
    flight.stats.update(
        kind="unfold",
        mount="arm",
        stance=name,
        prep_s=T,
        warm=False,
        tick_s=TICK,
        scaled=law.scale,
        unfold_m=moved,
        unfold_speed=speed,
        shoulder_on_s=active[0] * TICK if len(active) else None,
        burn=dict(
            push_s=(peak - speed) / acc,
            brake_s=peak / brake,
            coast_s=0.0,
            push_kN=f,
            brake_kN=b,
            speed=peak,
        ),
    )
    return flight
