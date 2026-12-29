"""Composed stride references and causal, load-confirmed changes of support."""

from dataclasses import dataclass

import numpy as np

from .gate import ControlError

LATERAL_DEADBAND = 0.005


@dataclass(frozen=True)
class Block:
    primitive: str
    steps: int

    @property
    def roles(self):
        if self.primitive == "jump":
            return ("takeoff", "landing")
        return (self.primitive,) * self.steps


@dataclass(frozen=True)
class Recipe:
    blocks: tuple[Block, ...]

    @classmethod
    def parse(cls, text):
        """Use the alternating step pairs and connector splines of ms_stride."""
        if not isinstance(text, str) or not text.strip():
            raise ValueError("Missing stride composition")
        blocks = []
        for i, token in enumerate(text.split()):
            if i % 2:
                if token not in ("jump", "accelerate"):
                    raise ValueError("Expected jump or accelerate")
                if blocks[-1].primitive != "run":
                    raise ValueError("The calibrated transitions start at running speed")
                blocks.append(Block(token, 2))
            else:
                name, _, n = token.partition(":")
                expected = "sprint" if i and blocks[-1].primitive == "accelerate" else "run"
                if (i and name != expected) or name not in ("run", "sprint"):
                    raise ValueError("Unexpected locomotion speed change")
                if not n.isdecimal() or int(n) < 2 or int(n) % 2:
                    raise ValueError("The calibrated strides require left/right pairs")
                blocks.append(Block(name, int(n)))
        if len(blocks) % 2 == 0:
            raise ValueError("A transition requires a following run")
        return cls(tuple(blocks))

    def __str__(self):
        return " ".join(
            f"{b.primitive}:{b.steps}" if b.primitive in ("run", "sprint") else b.primitive
            for b in self.blocks
        )

    @property
    def roles(self):
        return tuple(role for block in self.blocks for role in block.roles)

    def compose(self, p, fast, plan, wall):
        """Overlap three matching spline coefficients, never reset an integration state."""
        from ..ms_stride import repeated, sequence, shift

        regular = plan["running"]
        sprint = plan["sprint"]
        walls = []
        if len(self.blocks) == 1:
            item = self.blocks[0]
            pace, raw = (p, regular) if item.primitive == "run" else (fast, sprint)
            x, f = repeated(pace, *raw, item.steps)
            return x, f, walls
        x = f = None
        for i in range(1, len(self.blocks), 2):
            link = self.blocks[i]
            before, after = self.blocks[i - 1].steps, self.blocks[i + 1].steps
            jumping = link.primitive == "jump"
            end, terminal, source = (p, regular, "hurdle") if jumping else (fast, sprint, "accelerate")
            y, g = sequence(p, regular, end, terminal, plan[source], before=before, after=after)
            offset = 0.0
            if x is None:
                x, f = y, g
            else:
                cut = len(x) - before * p.step - 3
                offset = x[cut, 0] - y[0, 0]
                y = shift(y, offset)
                if not np.allclose(x[cut : cut + 3], y[:3], rtol=0, atol=1e-7):
                    raise ValueError("Discontinuous stride junction")
                x = np.vstack((x[:cut], y))
                f = np.vstack((f[:cut], g))
            if jumping:
                walls.append((wall[0] + (before - 4) * p.stride + offset, *wall[1:]))
        return x, f, walls


COURSE = Recipe.parse("run:4 jump run:2 accelerate sprint:6")


@dataclass(frozen=True)
class Stance:
    role: str
    foot: int
    start: float
    end: float

    @property
    def center(self):
        return 0.5 * (self.start + self.end)


def schedule(recipe, ref):
    """Compute time budgets from the reference without asserting any contact."""
    time = ref["t"]
    vertical = ref["forces"][:, 2].reshape((len(time), 2, -1)).sum(2)
    regions = np.flatnonzero(np.diff(np.r_[0, vertical.sum(1) > 1e-4, 0])).reshape(-1, 2)
    if len(regions) != len(recipe.roles):
        raise ValueError("Reference does not match the requested step sequence")
    stances = []
    for i, ((a, b), role) in enumerate(zip(regions, recipe.roles, strict=True)):
        foot = int(vertical[a:b].sum(0).argmax())
        if foot != i % 2:
            raise ValueError("The reference does not alternate support")
        stances.append(Stance(role, foot, float(time[a]), float(time[b - 1])))
    return tuple(stances)


class Phase:
    """Previous complete load interval and current inertial state only.

    A short impact need not be a landing. Require a load integral, allow
    brief unloading, and confirm liftoff before advancing to the next foot.
    """

    def __init__(self, stances, dt):
        self.stances = stances
        self.dt = dt
        self.index = 0
        self.phase = "approach"
        self.transitions = []
        self.contact = False
        self.dose = 0.0
        self.wrong = 0.0
        self.unloaded = 0.0
        self.early = 0.0
        self.handoff = 0.0
        self.last = -1

    def change(self, t, phase, vertical):
        self.phase = phase
        self.transitions.append(
            dict(
                time_s=float(t),
                phase=phase,
                index=self.index,
                vertical_m_s=float(vertical),
                impulse_BW_s=float(self.dose),
            )
        )

    def update(self, i, t, loads, vertical):
        if i != self.last + 1 or abs(t - i * self.dt) > 1e-8:
            raise ControlError("Missing or repeated balance sample")
        self.last = i
        if i == 0:
            if loads is not None:
                raise ControlError("No previous pressure interval at initialization")
            return
        if (
            loads is None
            or len(loads) != 2
            or not np.isfinite([*loads, vertical]).all()
            or min(loads) < -1e-6
        ):
            raise ControlError("Missing or malformed foot pressure")
        if self.index == len(self.stances):
            self.handoff += self.dt * float(sum(loads))
            if self.handoff >= 0.10:
                raise ControlError("Unexpected new support before handoff")
            return
        leg = self.stances[self.index]
        f = float(loads[leg.foot])
        self.wrong += self.dt * float(loads[1 - leg.foot])
        if self.wrong > 0.08:
            raise ControlError("Unplanned support foot")
        if not self.contact:
            if self.phase == "ascent" and vertical <= 0:
                self.change(t, "descent", vertical)
            if t > leg.start + 0.18:
                raise ControlError("Missing load before stance deadline")
            if t < leg.start - 0.15:
                self.early += self.dt * f
                if self.early > 0.06:
                    raise ControlError("Premature support")
                return
            if f > 0.05:
                self.dose += self.dt * f
            else:
                self.dose = 0.0
            if self.dose < 0.003:
                return
            if leg.role == "landing" and (self.phase != "descent" or vertical >= 0):
                raise ControlError("Landing without observed descent")
            self.contact = True
            self.change(t, leg.role, vertical)
        else:
            self.dose += self.dt * f
            self.unloaded = self.unloaded + self.dt if f < 0.03 else 0.0
            if t > leg.end + 0.18:
                raise ControlError("Missing liftoff before stance deadline")
            if self.unloaded < 0.018 or t < leg.end - 0.07:
                return
            if self.dose < 0.30:
                raise ControlError("Inadequate measured support impulse")
            if leg.role == "takeoff" and vertical <= 0:
                raise ControlError("No upward velocity after takeoff")
            self.contact = False
            self.change(t, "ascent" if leg.role == "takeoff" else "swing", vertical)
            self.index += 1
            self.dose = self.unloaded = self.wrong = self.early = 0.0

    @property
    def complete(self):
        return self.index == len(self.stances) and self.phase == "swing"


@dataclass
class Drift:
    """Translate the lateral reference using the observed free-flight velocity change."""

    launch_velocity: float
    lead: float
    decay: float
    offset: float = 0.0
    speed: float = 0.0
    placement: float = 0.0
    touched: float | None = None
    confirm_s: float = 0.0
    loading_s: float = 0.0

    def measure(self, t, dt, load, vy, remaining):
        if self.touched is not None:
            return
        if load > 0.03:
            # An isolated pressure spike cannot end the airborne correction.
            # Hold the last pre-impact velocity until a sustained load arrives.
            self.loading_s += dt
            if self.loading_s >= self.confirm_s:
                self.touched = t
            return
        self.loading_s = 0.0
        shift = vy - self.launch_velocity
        self.speed = shift if abs(shift) > LATERAL_DEADBAND else 0.0
        self.offset += self.speed * dt
        self.placement = self.lead * (self.offset + self.speed * max(0.0, remaining))

    def reference(self, t):
        if self.touched is None:
            return self.offset + self.placement, self.speed
        age = t - self.touched
        settle = np.exp(-age / self.decay)
        y = self.offset + self.placement + self.speed * self.decay * (1 - settle)
        v = self.speed * settle
        if age > 2.0:
            # Smoothly recover the original path after the first post-impact steps.
            fade = np.exp(-(((age - 2.0) / 3.0) ** 2))
            v = (v - 2 * (age - 2.0) * y / 9.0) * fade
            y *= fade
        return y, v


class Balance:
    """One causal skill switch and one reference correction for each command."""

    def __init__(self, recipe, ref, dt, mass, *, mode="sensed", lead=0.0, decay=0.5, confirm_s=0.0):
        from ..common import G0

        if mode not in ("sensed", "follow", "instant", "shared", "timed", "joint"):
            raise ValueError("Choose sensed, follow, instant, shared, timed or joint feedback")
        self.confirm_s = confirm_s
        self.phase = Phase(schedule(recipe, ref), dt)
        self.recipe = recipe
        self.mode = mode
        self.weight = float(mass * G0)
        self.gravity = G0
        self.landings = {
            i: float(np.interp(s.start, ref["t"], ref["com"][:, 2]))
            for i, s in enumerate(self.phase.stances)
            if s.role == "landing"
        }
        self.lead = lead
        self.decay = decay
        self.previous = None
        self.pressure = None
        self.drifts = []
        self.foot = None
        self.follow = None
        self.offsets = []
        self.errors = []

    def observe(self, i, t, pressure, velocity, height):
        self.pressure = None if pressure is None else np.asarray(pressure) / self.weight
        self.phase.update(i, t, self.pressure, velocity[2])
        state = self.phase.phase
        if state == "ascent" and self.previous != "ascent":
            self.drifts.append(
                Drift(float(velocity[1]), self.lead, self.decay, confirm_s=self.confirm_s)
            )
        if self.drifts and state in ("ascent", "descent", "landing"):
            distance = float(height) - self.landings[self.phase.index]
            v = float(velocity[2])
            remaining = (v + np.sqrt(max(0.0, v * v + 2 * self.gravity * distance))) / self.gravity
            drift = self.drifts[-1]
            drift.measure(t, self.phase.dt, float(sum(self.pressure)), float(velocity[1]), remaining)
            if self.foot is not None and drift.touched is None:
                drift.placement = self.foot.profile.placement(drift.speed, LATERAL_DEADBAND)
        self.previous = state

    def adjust(self, i, delta):
        if self.phase.last != i:
            raise ControlError("Missing synchronized balance observation")
        angle = float(np.linalg.norm(delta[3:6]))
        rate = float(np.linalg.norm(delta[29:32]))
        self.errors.append((angle, rate))
        if not np.isfinite(angle + rate) or angle > np.deg2rad(12) or rate > np.deg2rad(65):
            raise ControlError("Lost balance outside the monitored envelope")
        y = v = 0.0
        if self.mode in ("sensed", "follow", "shared", "instant"):
            for drift in self.drifts:
                shift, speed = drift.reference(i * self.phase.dt)
                y += shift
                v += speed
            delta[1] += y
            delta[27] += v
        self.offsets.append((y, v))

    def clearance_feedback(self, i, m, d, tau):
        if self.foot is None:
            return tau
        if self.follow is not None:
            # The first landing must have ended on measured unloading.
            # Stop at confirmed load or scheduled contact, whichever comes first.
            enabled = (
                self.phase.phase == "swing"
                and self.phase.index > 0
                and self.phase.stances[self.phase.index - 1].role == "landing"
                and i * self.phase.dt < self.follow.end
            )
            if enabled:
                return self.follow.command(i, m, d, tau, True)
        triggered = self.phase.complete and any(drift.speed for drift in self.drifts)
        return self.foot.command(i, m, d, tau, triggered)

    def finish(self, z):
        z["balance_offset"] = np.asarray(self.offsets)
        z["posture_error"] = np.asarray(self.errors)
        if self.foot is not None:
            z["swing_foot"] = self.foot.log
        if self.follow is not None:
            z["follow_foot"] = self.follow.log
