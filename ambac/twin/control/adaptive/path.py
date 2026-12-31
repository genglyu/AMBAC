"""A proposed shape from practice, adjusted after a new accelerometer survey.

Only validated short-horizon joint torques can be sent. No stored torque,
mass, predicted angle, or receipt from a book is an execution observation.
"""

import json
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
from scipy.integrate import cumulative_simpson
from scipy.interpolate import CubicSpline

from ....spatial import Arc, Connection
from ...authority import DIRECTIONS
from ...fleet import catalogue_digest
from ...pace import T0, basis
from ..gate import digest
from ..packet import frozen
from ..spline import SETTINGS
from ..spline_clock import MAX_KNOTS, clamped
from .body import PERIOD, STEP, calibrated
from .deform import TrimClearance, correct
from .identify import InsufficientEvidence
from .policy import Feedback, Strategy, attitude, inertial_projection
from .preview import Preview, driver

# This is the supplementary survey-and-shape grant in 40 ms ticks.
MAX_TICKS = 2250
TRIM = 12
DAMP = 45
VERSION = "ambac.optical_shape.2"
MARGIN = 0.008


def phase_clock(clock):
    s = np.linspace(0.0, 1.0, 2001)
    stamps = cumulative_simpson(T0 / np.sqrt(basis(len(clock), s)[0] @ clock), x=s, initial=0.0)
    return float(stamps[-1]), CubicSpline(stamps / stamps[-1], s)


def time_estimate(body, origin, offsets, clock):
    """Stretch the learned clock for the inferred speed and torque limits."""
    duration, spline = phase_clock(clock)
    path = clamped(offsets)
    steps = max(120, 12 * len(offsets))
    times = np.linspace(0.0, 1.0, steps + 1)
    phase = np.clip(spline(times), 0.0, 1.0)
    velocity = spline(times, 1)[:, None] / duration
    acceleration = spline(times, 2)[:, None] / duration**2
    q = origin + path(phase)
    dq = path(phase, 1) * velocity
    ddq = path(phase, 2) * velocity**2 + path(phase, 1) * acceleration
    arc = Arc(Connection(body.m), offsets, steps, trajectory=(q, dq, ddq))
    tau = arc.effort(np.zeros(3))[0]
    speed = float(np.max(abs(dq) / body.speed))
    torque = float(np.max(abs(tau) / body.effort))
    ratio = max(1.06, speed / 0.92, (torque / 0.87) ** 0.5)
    if not np.isfinite(ratio):
        raise ArithmeticError("No finite timing prediction")
    return max(20, int(np.ceil(duration * ratio / PERIOD - 1.0e-9))), dict(
        original_s=duration, predicted_speed=speed, predicted_torque=torque, dilation=ratio
    )


@dataclass(frozen=True)
class Motion:
    offsets: np.ndarray
    clock: np.ndarray
    count: int
    protect: bool = True
    dense: bool = True
    trim: int = TRIM
    anticipate: bool = False
    keep_inertia: bool = False
    interleave: bool = False

    @property
    def ticks(self):
        return self.slew_ticks + DAMP

    @property
    def slew_ticks(self):
        return self.count + self.trim

    @property
    def name(self):
        ref = dict(
            offsets=self.offsets.tolist(),
            clock=self.clock.tolist(),
            protect=self.protect,
            dense=self.dense,
            trim=self.trim,
        )
        if self.anticipate:
            ref["anticipate"] = True
            ref["keep_inertia"] = self.keep_inertia
        if self.interleave:
            ref["interleave"] = True
        return f"shape.{self.count}.{digest(ref)[:16]}"

    def slower(self, state):
        """A second clock proposal for the same path, within the same lease."""
        reserve = MAX_TICKS - round(state.t / PERIOD) - 1 - DAMP - 42
        count = min(reserve, int(np.ceil(1.32 * self.count)))
        if not self.dense or count < self.count:
            return None
        return replace(self, count=count, trim=42)

    def track(self, q0):
        """Discretize the continuous path on the command grid, starting at a fresh reading."""
        _, spline = phase_clock(self.clock)
        knots = np.linspace(0.0, 1.0, self.count + 1)
        s = np.clip(spline(knots), 0.0, 1.0)
        velocity = spline(knots, 1)[:, None] / (self.count * PERIOD)
        path = clamped(self.offsets)
        return q0 + path(s), path(s, 1) * velocity


class PathFeedback:
    """Shape feedback until the last knot, then a small attitude trim with joint damping."""

    def __init__(self, body, state, goal, choice):
        if body.fixture.contact or choice.offsets.shape[1] != body.n:
            raise InsufficientEvidence("Shape and free-body dimensions disagree")
        self.body = body
        self.choice = choice
        self.goal = goal
        self.q, self.v = choice.track(state.q[7:])
        self.servo = None
        self.guard = TrimClearance(body)
        self.preview = Preview(body, interleave=choice.interleave) if choice.anticipate else None
        self.last_review = None

    def action(self, i, state):
        self.last_review = None
        n = self.choice.count
        if i >= n:
            if self.servo is None:
                tail = Strategy("margin", self.choice.trim, DAMP, True)
                self.servo = Feedback(self.body, state, self.goal, tail)
            tau = self.servo.action(i - n, state)
            if not self.choice.protect or i >= n + self.choice.trim + 16:
                return tau
            proposed = self.guard.project(self.body, state, tau)
            if self.choice.dense:
                # Scale a near-terminal request before submission. Neither
                # the gate nor the verifier modifies accepted motor values.
                return proposed / max(1.0, float(np.max(abs(proposed) / self.body.effort)) / 0.96)
            return proposed
        if self.preview is not None:
            self.last_review = self.preview.schedule(self, i, state)
        return driver(self.body, state, self.q[i], self.v[i], self.v[i + 1])


def feedback(body, state, goal, choice, *, force):
    if isinstance(choice, Motion):
        if force is not None:
            raise InsufficientEvidence("A shape cannot promise a contact force")
        return PathFeedback(body, state, goal, choice)
    return Feedback(body, state, goal, choice, force=force)


def read_strokes(path):
    """Validate the compressed, symmetric-end layout without allocating an arbitrary spline."""
    src = json.loads(Path(path).read_text())
    if (
        not isinstance(src, dict)
        or set(src) != {"catalogue_sha256", "context", "strokes"}
        or src["catalogue_sha256"] != catalogue_digest()
    ):
        raise ValueError("Invalid practice library")
    rows = src["strokes"]
    if not isinstance(rows, list) or not 1 <= len(rows) <= 2 * len(DIRECTIONS) * len(SETTINGS):
        raise ValueError("Unexpected practice count")
    seen = set()
    library = []
    axes = {}
    for row in rows:
        if not isinstance(row, dict) or set(row) != {
            "vehicle",
            "missing",
            "direction",
            "joints",
            "offsets_rad",
            "clock_coefficients",
            "layout",
        }:
            raise ValueError("Invalid periodic proposal")
        name = row["vehicle"]
        part = row["missing"]
        i = row["direction"]
        spec = row["layout"]
        if (
            not isinstance(name, str)
            or name not in SETTINGS
            or part not in ("left_arm", "right_arm")
            or type(i) is not int
            or not 0 <= i < len(DIRECTIONS)
            or (name, part, i) in seen
            or not isinstance(spec, list)
            or len(spec) != 3
            or any(type(n) is not int or n < 1 for n in spec)
        ):
            raise ValueError("Ambiguous periodic proposal")
        seen.add((name, part, i))
        if (name, part) not in axes:
            axes[name, part] = list(calibrated(name, (part,)).names)
        if row["joints"] != axes[name, part]:
            raise ValueError("Incorrect surviving joint order")
        cycle, copies, ends = spec
        k = np.array(row["offsets_rad"], float)
        c = np.array(row["clock_coefficients"], float)
        if (
            cycle * copies + ends * 2 > 320
            or cycle + 2 * ends > MAX_KNOTS
            or k.shape != (cycle + 2 * ends, len(row["joints"]))
            or c.ndim != 1
            or not 4 <= len(c) <= 128
            or not np.isfinite(k).all()
            or np.max(abs(k)) > 2 * np.pi
            or not np.isfinite(c).all()
            or c.min() < 1e-5
            or c.max() > 1e8
        ):
            raise ValueError("Bad periodic controls")
        idx = [
            *range(ends),
            *list(range(ends, ends + cycle)) * copies,
            *range(ends + cycle, 2 * ends + cycle),
        ]
        weights = np.eye(len(k))[idx]
        library.append(
            (
                name,
                part,
                i,
                tuple(row["joints"]),
                frozen(k, k.shape),
                frozen(c, c.shape),
                frozen(weights, weights.shape),
            )
        )
    return tuple(library), digest(src)


@dataclass(frozen=True)
class PathBook:
    """Read geometry only, in the order of the 26 registered calibration axes."""

    entries: tuple
    identity: str
    deform: bool
    protect: bool = True
    dense: bool = True
    strokes: tuple = ()
    practice: str | None = None
    travel: bool = True
    anticipate: bool = False
    keep_inertia: bool = False
    interleave: bool = False

    @classmethod
    def read(
        cls, source, *, deform=True, strokes=None, anticipate=False, keep_inertia=False, interleave=False
    ):
        if type(interleave) is not bool or (interleave and not anticipate):
            raise ValueError("Intermediate reference checks require anticipation")
        if type(keep_inertia) is not bool or (keep_inertia and not anticipate):
            raise ValueError("Keeping the survey inertia requires anticipation")
        if type(anticipate) is not bool or (anticipate and not deform):
            raise ValueError("Anticipation requires shape repair")
        raw = json.loads(Path(source).read_text())
        if (
            not isinstance(raw, dict)
            or set(raw) != {"catalogue_sha256", "sources", "trajectories"}
            or raw["catalogue_sha256"] != catalogue_digest()
            or type(deform) is not bool
        ):
            raise ValueError("Invalid shape book")
        candidates = raw["trajectories"]
        if not isinstance(candidates, dict):
            raise ValueError("Shape entries must be a mapping")
        entries = []
        for name in sorted(SETTINGS):
            n = len(calibrated(name).names)
            for i in range(len(DIRECTIONS)):
                label = f"{name}-{i:02d}"
                item = candidates.get(label)
                if not isinstance(item, dict) or set(item) != {
                    "index",
                    "offsets_rad",
                    "clock_coefficients",
                }:
                    raise ValueError(f"Missing or invalid shape for {label}")
                offsets = np.asarray(item["offsets_rad"], float)
                clock = np.asarray(item["clock_coefficients"], float)
                if (
                    type(item["index"]) is not int
                    or item["index"] < 0
                    or offsets.ndim != 2
                    or offsets.shape[1] != n
                    or not 1 <= len(offsets) <= MAX_KNOTS
                    or clock.ndim != 1
                    or not 4 <= len(clock) <= 128
                    or not np.isfinite(offsets).all()
                    or not np.isfinite(clock).all()
                    or np.max(abs(offsets)) > 2 * np.pi
                    or clock.min() < 1e-5
                    or clock.max() > 1e8
                ):
                    raise ValueError(f"Invalid shape or clock values for {label}")
                entries.append((name, i, frozen(offsets, offsets.shape), frozen(clock, clock.shape)))
        if len(candidates) != len(entries):
            raise ValueError("Unrecognized shape entries")
        practice, identity = read_strokes(strokes) if strokes else ((), None)
        return cls(
            tuple(entries),
            digest(raw),
            deform,
            strokes=practice,
            practice=identity,
            anticipate=anticipate,
            keep_inertia=keep_inertia,
            interleave=interleave,
        )

    def record(self):
        return dict(
            mode="paths",
            book=self.identity,
            practice=self.practice,
            travel=self.travel,
            deform=self.deform,
            trim_clearance=self.protect,
            dense=self.dense,
            version=VERSION,
            **({"interleave": True} if self.interleave else {}),
            **({"anticipate": True, "keep_inertia": self.keep_inertia} if self.anticipate else {}),
        )

    def suggest(self, estimate, state, target, force, turn):
        original = self.record()
        body = estimate.body
        if body.craft.name not in SETTINGS:
            return None, original | dict(skipped="unregistered_geometry")
        if body.fixture.contact or force is not None or body.n < 3:
            return None, original | dict(skipped="not_free_or_too_few_axes")
        if np.linalg.norm(turn) < 1e-6:
            return None, original | dict(skipped="no_direction")
        i = int(np.argmax(DIRECTIONS @ np.asarray(turn)))
        knots, clock = next(
            (k, c) for name, index, k, c in self.entries if name == body.craft.name and index == i
        )
        offsets = knots[:, estimate.indices]
        pattern = None
        for name, part, index, joints, k, c, layout in self.strokes:
            if (
                name == body.craft.name
                and index == i
                and estimate.record["missing"] == [part]
                and tuple(body.names) == joints
            ):
                offsets, clock, pattern = k, c, layout
                break
        original.update(direction=i, periodic=pattern is not None, before=digest(offsets.tolist()))
        history = []
        try:
            model = body.replica(step=STEP)
            model.reset(inertial_projection(model, state))
            start = model.step(np.zeros(body.n))
            if self.deform:
                offsets, history = correct(
                    offsets,
                    model,
                    start.q[7:],
                    attitude(start).inv() * target,
                    dense=self.dense,
                    pattern=pattern,
                )
            if pattern is not None:
                offsets = pattern @ offsets
            count, timing = time_estimate(model, start.q[7:], offsets, clock)
            original.update(timing=timing)
        except (ArithmeticError, np.linalg.LinAlgError) as exc:
            return None, original | dict(skipped=str(exc))
        # The survey itself, one passive handover and the complete trim must fit.
        if (round(state.t / PERIOD) + 1 + count + TRIM + DAMP) > MAX_TICKS:
            return None, original | dict(skipped="outside_grant")
        motion = Motion(
            frozen(offsets, offsets.shape),
            clock,
            count,
            self.protect,
            self.dense,
            anticipate=self.anticipate,
            keep_inertia=self.keep_inertia,
            interleave=self.interleave,
        )
        return motion, original | dict(
            candidate=motion.name,
            corrections=history,
            offsets_rad=offsets.tolist(),
            clock_coefficients=clock.tolist(),
            ticks=count,
        )
