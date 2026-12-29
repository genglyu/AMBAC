"""Frozen-configuration estimates for shortlisting, computed only from the inferred system."""

import numpy as np

from .body import PERIOD
from .identify import InsufficientEvidence
from .policy import Feedback, inertial_projection, repertoire

NAMES = (
    (
        "turn_x",
        "turn_y",
        "turn_z",
        "angle",
        "axes",
        "robot_kg",
        "payload_kg",
        "rigid",
        "push",
        "tow",
        "goal_N",
        "stiffness",
        "damping",
        "reach_change",
        "initial_load",
        "distance",
        "speed",
        "axis_x",
        "axis_y",
        "axis_z",
        "condition",
    )
    + tuple(
        f"{method}_{key}"
        for method in ("motion", "energy", "margin")
        for key in ("travel", "work", "effort", "speed", "headroom", "short", "long")
    )
    + tuple(
        f"{method}_{key}"
        for method in ("energy", "margin")
        for key in ("cost_delta", "work_delta", "effort_delta", "travel_delta")
    )
)


def describe(body, state, target, force):
    """One passive model step, then approximate the slew using its initial Jacobian.

    For a quintic unit step the peak speed is 15/8 and the peak acceleration
    is 10/sqrt(3). This ignores path curvature and changes in loading. These
    estimates are inputs to the adviser, never a pass/fail trajectory check.
    """
    b = body.replica(step=PERIOD / 4)
    b.reset(inertial_projection(b, state))
    start = b.step(np.zeros(b.n))
    contact = b.fixture.contact
    short = next(repertoire(contact))
    servo = Feedback(b, start, target, short, force=force)
    m, f = b.dynamics(start)
    base = np.linalg.solve(m[:6, :6], np.column_stack((f[:6], -m[:6, 6:])))
    k, bias = base[:, 1:], base[:, 0]
    h = m[6:, 6:] + m[6:, :6] @ k
    a = k[3:]
    rhs = servo.turn
    change = distance = load = rate = 0.0
    axis = np.zeros(3)
    if contact:
        distance = float(b.d.ten_length[0])
        rate = float(b.d.ten_velocity[0])
        delta = b.d.site("line_end").xpos - b.d.site("line_origin").xpos
        axis = servo.origin.inv().apply(delta / distance)
        load = b.fixture.stiffness_N_m * (distance - b.fixture.length_m)
        if force is not None:
            line, _ = servo.line(start, k, bias, 0, 0, 0)
            change = servo.destination - distance
            a = np.vstack((a, line))
            rhs = np.r_[rhs, change]
    result = [
        *servo.turn,
        np.linalg.norm(servo.turn),
        b.n,
        b.mass - b.payload,
        b.payload,
        b.fixture.kind == "rigid",
        b.fixture.kind == "push",
        b.fixture.kind == "cable",
        force or 0,
        b.fixture.stiffness_N_m,
        b.fixture.damping_Ns_m,
        change,
        load,
        distance,
        rate,
        *axis,
        np.log1p(np.linalg.cond(a)),
    ]
    q = start.q[7 : 7 + b.n]
    margin = np.minimum(b.high - q, q - b.low)
    duration = short.slew_ticks * PERIOD
    for inverse in (a.T, np.linalg.solve(h, a.T), np.clip(margin, 0.01, 0.7)[:, None] ** 2 * a.T):
        step = inverse @ np.linalg.solve(a @ inverse, rhs)
        impulse = h @ step
        travel = np.abs(step).sum()
        work = 0.5 * (1.875 / duration) ** 2 * np.abs(impulse * step).sum()
        torque = 10 / np.sqrt(3) * np.max(abs(impulse) / b.effort) / duration**2
        speed = 1.875 * np.max(abs(step) / b.speed) / duration
        headroom = np.min(np.minimum(b.high - q - step, q + step - b.low))
        scores = [duration * r + (work / 20_000 + torque) / r**2 + 0.1 * travel for r in (1, 1.5)]
        result.extend([travel, work, torque, speed, headroom, *scores])
    motion, energy, margin = np.asarray(result[-21:]).reshape(3, 7)
    for row in (energy, margin):
        result.extend((row - motion)[[5, 1, 2, 0]])
    x = np.asarray(result, dtype=float)
    if x.shape != (len(NAMES),) or not np.isfinite(x).all():
        raise InsufficientEvidence("No reliable frozen-configuration features")
    return x


def approximate(x):
    """Constant-configuration comparison with no fitted weights."""
    return np.array(
        [
            x[NAMES.index(f"{method}_{duration}")]
            for duration in ("short", "long")
            for method in ("motion", "energy", "margin")
        ]
    )
