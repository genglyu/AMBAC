"""Limited, continuous nozzle steering, independent of limb motion.

Each large nozzle is represented by one unit reaction vector. A small cone LP
supplies raw directions. Smooth bounded-rate commands are evaluated at every
RK4 stage. With directions fixed at the middle of a control period, the usual
physical one-way throttle allocator still closes the force and torque loop.
"""

from copy import copy
from dataclasses import asdict, dataclass
from time import perf_counter

import numpy as np
from scipy.interpolate import BSpline
from scipy.ndimage import gaussian_filter1d

from .clearance import frames
from .common import D2R, unit
from .path import demand


@dataclass(frozen=True)
class Limits:
    main_deg: float = 15.0
    leg_deg: float = 10.0
    main_deg_s: float = 30.0
    leg_deg_s: float = 45.0

    def __post_init__(self):
        if not (0 <= self.main_deg <= 35 and 0 <= self.leg_deg <= 35):
            raise ValueError("Nozzle half-angle must be 0 to 35 degrees")
        if not (0 < self.main_deg_s <= 180 and 0 < self.leg_deg_s <= 180):
            raise ValueError("Nozzle rate must be positive and at most 180 degrees per second")


def clips(a, limit):
    scale = np.linalg.norm(a, axis=-1, keepdims=True)
    return a * np.minimum(1.0, limit[:, None] / np.maximum(1.0e-12, scale))


class Fan:
    """Inscribed ray fan as an LP relaxation for finding directions, not throttles."""

    def __init__(self, rig, ids, basis, angles, facets=12):
        theta = np.arange(facets) * (2 * np.pi / facets)
        unit_circle = np.stack([np.cos(theta), np.sin(theta)], axis=1)
        off = unit_circle[None, :, :] * np.tan(angles)[:, None, None]
        local = unit(np.concatenate([off, np.ones((*off.shape[:2], 1))], axis=-1))
        directions = np.einsum("ijk,irk->irj", basis, local)
        self.ids = ids
        self.facets = facets
        self.label = np.r_[np.arange(rig.ng), np.repeat(ids, facets)]
        self.rays = directions.reshape(-1, 3)
        self.local = local
        self.aux = rig.aux[self.label]
        self.selector = self.label[None, :] == ids[:, None]
        self.cap = rig.cap[self.label]
        self.cost = rig.cost[self.label]

    def steer(self, rig, x):
        N = rig.ng
        lab, ids = self.label, self.ids
        R = rig.d.xmat[rig.bodies[lab[N:]]].reshape(-1, 3, 3)
        n = np.vstack([x.n, (R @ self.rays[..., None])[..., 0]])
        M = np.cross(x.r[lab] - x.c, n)
        u = rig.d.xaxis[1:]
        D = (u @ M.T - np.cross(u, rig.d.xanchor[1:] - x.c) @ n.T) * rig.ancestor[:, lab]
        # The cone is convex. The vector sum of each group of virtual rays
        # has norm no larger than that group's sum of nonnegative lengths.
        A = np.vstack([n.T, M.T, self.aux, self.selector, D])
        rhs = x.w * 0.001
        lo = np.r_[rhs, np.full(len(ids) + 1, -np.inf), (x.tau - rig.effort) * 0.001]
        hi = np.r_[rhs, rig.bank * 0.001, rig.cap[ids], (x.tau + rig.effort) * 0.001]
        y = np.maximum(0.0, rig.lp.solve(self.cost, A, lo, hi, self.cap))
        F = (y[N:].reshape(len(ids), self.facets, 1) * self.local).sum(axis=1)
        F[:, 2] += y[ids]
        return F


class Steering:
    """A C2 spline of tangent coordinates inside a cone at each mounting point."""

    def __init__(self, rig, timed, limits=Limits(), *, seconds=None, spacing=0.12, smoothing=0.24):
        start = perf_counter()
        self.limits = limits
        self.duration = t = timed.seconds() if seconds is None else seconds
        cone = np.where(rig.main, limits.main_deg, limits.leg_deg)
        self.ids = ids = np.flatnonzero(rig.usable & ~rig.aux & (cone > 0))
        if not len(ids):
            raise ValueError("No movable nozzles enabled")
        self.half = cone[ids] * D2R
        self.rate = np.where(rig.main[ids], limits.main_deg_s, limits.leg_deg_s) * D2R
        self.basis = frames([rig.ports[i]["axis"] for i in ids])
        fan = Fan(rig, ids, self.basis, self.half)
        n = max(20, int(np.ceil(t / spacing)))
        self.h = h = t / n
        reference = timed.sample(np.linspace(0, t, n + 1), t)
        F = np.array([fan.steer(rig, demand(rig, reference[i])) for i in range(n + 1)])
        # Average desired vectors weighted by their thrust. Unused nozzles
        # can slew towards their next burn before any throttle is requested.
        F = gaussian_filter1d(F, max(0.5, smoothing / h), axis=0, mode="nearest")
        slope = F[:, :, :2] / (F[:, :, 2:] + 0.0005 * rig.cap[ids, None])
        self.fit(slope)
        self.fit_ms = (perf_counter() - start) * 1000.0

    def fit(self, slope):
        n = len(slope) - 1
        h = self.h = self.duration / n
        slope[[0, 1, -2, -1]] = 0.0
        limit = self.rate * h
        # Forward clipping + backward clipping. The first and last two
        # coefficients are neutral, so the endpoints have zero angular rate.
        for i in range(1, n + 1):
            slope[i] = slope[i - 1] + clips(slope[i] - slope[i - 1], limit)
        slope[-2:] = 0.0
        for i in range(n - 2, -1, -1):
            slope[i] = slope[i + 1] + clips(slope[i] - slope[i + 1], limit)
        self.ctrl = slope
        self.channel_gain = np.ones(len(self.ids))
        self.retries = []
        self.set_gain(1.0)

    def rephase(self, clock, new_clock):
        """Resample the program at new times and reimpose the slew limit."""
        result = copy(self)
        result.duration = new_clock.seconds()
        n = max(24, int(np.ceil(result.duration / 0.06)))
        phase = new_clock.phase(np.linspace(0.0, 1.0, n + 1))
        t = self.duration * np.clip(clock.stamp(phase), 0.0, 1.0)
        result.fit(self.spline(t))
        return result

    def stretch(self, seconds):
        if seconds < self.duration - 1.0e-9:
            raise ValueError("Retiming may only stretch a certified steering schedule")
        self.h *= seconds / self.duration
        self.duration = seconds
        self.set_gain(self.gain)
        return self

    def set_gain(self, gain):
        if not 0 <= gain <= 1:
            raise ValueError("Invalid deflection scale")
        self.gain = float(gain)
        c = np.pad(self.ctrl * gain * self.channel_gain[:, None], ((1, 1), (0, 0), (0, 0)), mode="edge")
        # Unit vector normalization on the plane z=1 cannot increase the
        # derivative norm. Cubic B-spline derivatives are convex combinations
        # of the control-point differences divided by h.
        self.bound = np.linalg.norm(np.diff(c, axis=0), axis=-1).max(0) / self.h
        self.angular_bound = np.arctan(np.linalg.norm(c, axis=-1).max(0))
        if np.any(self.bound > self.rate + 1e-9) or np.any(self.angular_bound > self.half + 1e-9):
            raise AssertionError("Nozzle motion exceeds its envelope")
        self.spline = BSpline(np.arange(-3, len(c) + 1) * self.h, c, 3)
        return self

    def restrict(self, rig, contacts):
        """A grazing nozzle loses authority over its whole smooth schedule.

        Altering one sample in isolation could break the slew-rate limit.
        Never suppress a clearance failure in the final integrated trace.
        """
        labels = {k.split("/")[0] for k in contacts}
        bad = np.array([rig.names[i] in labels for i in self.ids]) & (self.channel_gain > 0)
        if not np.any(bad) or not self.gain:
            return False
        self.channel_gain[bad] *= 0.60
        self.channel_gain[self.channel_gain < 0.15] = 0.0
        self.retries.append(dict(plume=contacts.copy()))
        self.set_gain(self.gain)
        return True

    def directions(self, t):
        x = self.spline(np.clip(np.atleast_1d(t), 0, self.duration))
        v = unit(np.concatenate([x, np.ones((*x.shape[:2], 1))], axis=2))
        return np.einsum("pji,tpi->tpj", self.basis, v)

    def report(self, rig, z):
        v = z["gimbal"]
        beta = 2 * np.arcsin(np.clip(np.linalg.norm(v - self.basis[:, :, 2], axis=2) * 0.5, 0, 1)) / D2R
        omega = (
            2
            * np.arcsin(np.clip(np.linalg.norm(np.diff(v, axis=0), axis=2) * 0.5, 0, 1))
            / (D2R * z["t"][1])
        )
        lit = z["u"][:, self.ids] > 0.05 * rig.caps[self.ids]
        pos = rig.main[self.ids]
        return dict(
            limits=asdict(self.limits),
            fit_ms=self.fit_ms,
            gain=self.gain,
            gains=(self.channel_gain * self.gain).tolist(),
            retries=self.retries,
            ids=self.ids.tolist(),
            names=[rig.names[i] for i in self.ids],
            nominal_axes=self.basis[:, :, 2].tolist(),
            active_peak_deg=np.where(lit, beta, 0.0).max(axis=0).tolist(),
            peak_deg=beta.max(0).tolist(),
            peak_deg_s=omega.max(0).tolist(),
            bound_deg_s=(self.bound / D2R).tolist(),
            main_deg=float(np.max(np.where(lit, beta, 0.0)[:, pos], initial=0.0)),
            leg_deg=float(np.max(np.where(lit, beta, 0.0)[:, ~pos], initial=0.0)),
        )


def retime(rig, timed, program, loss, *, relax_time=False):
    """One phase optimization with frozen directions, then certify a refit.

    Compare two physical schedules. The full closed loop and plume checks still
    follow selection. The LP grid is a predictor, never a forward simulation.
    """
    from .pace import RESERVE, Grid, Timed

    t0 = perf_counter()
    count = len(timed.c)
    n = max(121, 8 * count - 7)
    old = Grid(rig, timed.path, n=n, count=count, steering=(timed, program))
    base = old.metrics(timed.c)
    c, iterations, _ = old.solve()
    target = Timed(timed.path, c)
    new = program.rephase(timed, target)
    grid = Grid(rig, timed.path, n=4 * n - 3, count=count, steering=(target, new))
    peak = grid.assess(c)
    c = c * min(1.0, (1.0 - RESERVE) / peak)
    metrics = grid.metrics(c)
    if relax_time:
        c = c / (loss.dilation(metrics) ** 2)
        metrics = grid.metrics(c)
    chosen = Timed(timed.path, c)
    new.stretch(chosen.seconds())
    accept = loss.value(*metrics) < loss.value(*base)
    details = dict(
        original_s=timed.seconds(),
        candidate_s=chosen.seconds(),
        peak_refit=peak,
        benchmark=list(base),
        predicted=list(metrics),
        selected="refit" if accept else "original",
        iterations=iterations,
        retime_ms=(perf_counter() - t0) * 1000.0,
    )
    return (chosen, new, details) if accept else (timed, program, details)
