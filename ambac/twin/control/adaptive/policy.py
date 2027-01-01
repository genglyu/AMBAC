"""Local body-frame attitude servo and short, isolated model predictions."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .body import MAX_SHIFT_M, PERIOD, Sample
from .identify import InsufficientEvidence


@dataclass(frozen=True)
class Strategy:
    allocation: str
    slew_ticks: int
    settle_ticks: int
    coast: bool
    energy_percent: int | None = None
    tracking_window: int | None = None

    def __post_init__(self):
        p = self.energy_percent
        if p is not None and (type(p) is not int or not 0 < p < 100 or self.allocation != "motion"):
            raise ValueError("Expected an interior motion/energy blend")

    @property
    def ticks(self):
        return self.slew_ticks + self.settle_ticks

    @property
    def name(self):
        mode = self.allocation if self.energy_percent is None else f"blend{self.energy_percent}"
        label = f"{mode}.{self.slew_ticks}.{self.settle_ticks}"
        return label if self.tracking_window is None else f"{label}.track{self.tracking_window}"


def proposal(contact, ticks, energy, margin=False):
    """An inferred blend can vary timing only between the two existing durations."""
    low, high = (16, 24) if contact else (24, 36)
    if type(ticks) is not int or not low <= ticks <= high:
        raise ValueError("Outside the strategy duration range")
    if type(energy) is not int or not 0 <= energy <= 100 or (margin and energy):
        raise ValueError("Outside the allocation range")
    mode = "margin" if margin else "energy" if energy == 100 else "motion"
    return Strategy(
        mode, ticks, 12 if contact else 45, not contact, energy if 0 < energy < 100 else None
    )


def repertoire(contact):
    for ticks in (16, 24) if contact else (24, 36):
        for mode in ("motion", "energy", "margin"):
            yield Strategy(mode, ticks, 12 if contact else 45, coast=not contact)


def attitude(state):
    return Rotation.from_quat(state.q[3:7], scalar_first=True)


def inertial_projection(body, sample):
    """Conserve the known zero initial momentum on a free prediction copy."""
    if body.fixture.contact:
        return sample
    mat, _ = body.dynamics(sample)
    v = sample.v.copy()
    v[:6] = -np.linalg.solve(mat[:6, :6], mat[:6, 6:] @ v[6:])
    return Sample(sample.q, v, sample.t)


def reserve_stops(body, state, task, inertia, acceleration):
    """Redistribute a demand before the next sample plus the damping tail.

    The command is held for one period. A subsequent -10*v servo needs
    approximately v/10 additional travel. Check that prediction against
    each measured stop, with a small reserve for the integration interval.
    Keep the same instantaneous attitude and contact acceleration rows.
    The independent rollout still checks the actual trace at every step.
    """
    q = state.q[7 : 7 + body.n]
    v = state.v[6 : 6 + body.n]
    tail = 0.1
    scale = PERIOD * (0.5 * PERIOD + tail)
    origin = q + v * (PERIOD + tail)
    margin = np.minimum(0.0015, 0.08 * (body.high - body.low))
    lower = (body.low + margin - origin) / scale
    upper = (body.high - margin - origin) / scale
    if np.all(acceleration >= lower) and np.all(acceleration <= upper):
        return acceleration
    # The inverse metric restricted to the task null space. Each binding
    # joint removes one direction from the remaining correction space.
    metric = np.linalg.inv(inertia)
    basis = metric @ task.T
    free = metric - basis @ np.linalg.solve(task @ basis, basis.T)
    result = acceleration.copy()
    for _ in range(body.n):
        error = np.clip(result, lower, upper) - result
        j = np.argmax(abs(error))
        if abs(error[j]) < 1e-9:
            return result
        if free[j, j] <= 1e-12:
            break
        column = free[:, j] / free[j, j]
        result += error[j] * column
        free -= np.outer(column, free[j])
    raise InsufficientEvidence("Insufficient joint travel for this task")


class Feedback:
    """Use the Schur complement of the unactuated floating base.

    Each action uses a fresh optical estimate. The candidate changes the
    metric used to distribute accelerations among the available joints.
    """

    def __init__(self, body, state, goal, choice, *, force=None):
        self.body = body
        self.choice = choice
        self.origin = attitude(state)
        self.turn = (self.origin.inv() * goal).as_rotvec()
        self.start_wxyz = self.origin.as_quat(scalar_first=True)
        self.base_rhs = np.empty((6, 1 + body.n))
        self.force = force
        if force is not None:
            if not body.fixture.contact:
                raise InsufficientEvidence("Force goal requires an observed moving contact")
            body.load(state)
            self.initial_length = float(body.d.ten_length[0])
            sign = 1 if body.fixture.kind == "cable" else -1
            self.destination = body.fixture.length_m + sign * force / body.fixture.stiffness_N_m
            self.reviewed_destination = self.destination
            if self.destination < 0.25:
                raise InsufficientEvidence("Requested compression exceeds observed gap")

    def revise_load(self, body):
        """Update the local force mapping while keeping the selected strategy and phase."""
        if not body.fixture.contact or body.fixture.kind != self.body.fixture.kind:
            raise InsufficientEvidence("Unexpected contact transition")
        if self.force is not None:
            sign = 1 if body.fixture.kind == "cable" else -1
            destination = body.fixture.length_m + sign * self.force / body.fixture.stiffness_N_m
            if destination < 0.25:
                raise InsufficientEvidence("Revised compression exceeds observed gap")
            if abs(destination - self.reviewed_destination) > MAX_SHIFT_M:
                return "force_destination"
            self.destination = destination
        self.body = body
        return None

    def phase(self, i):
        ticks = self.choice.slew_ticks
        t = min(i / ticks, 1.0)
        phase = t**3 * (10 - 15 * t + 6 * t * t)
        speed = 30 * t * t * (1 - t) ** 2 / (ticks * PERIOD)
        return phase, speed

    def attitude_weight(self, i):
        """Hand the final free-body settling interval to joint damping.

        With no external wrench and zero initial momentum, cancelling joint
        rates also arrests the hull. Continuing to track every optical
        fluctuation can inject new joint velocity just before motor cutoff.
        An active push or tow needs full attitude feedback throughout.
        """
        if not self.choice.coast or self.body.fixture.contact:
            return 1.0
        remaining = self.choice.ticks - i
        return min(1.0, max(0.0, (remaining - 10) / 15))

    def line(self, state, K, b, phase, speed, following):
        """Radial acceleration of the free object relative to the hand.

        Transfer momentum through a tension/compression constraint while
        the other three task rows stabilize the hull.
        """
        body = self.body
        d, m = body.d, body.m
        tip = d.site("line_origin").xpos
        relative = d.site("line_end").xpos - tip
        length = np.linalg.norm(relative)
        if length < 0.05:
            raise InsufficientEvidence("Degenerate contact line")
        normal = relative / length
        J = np.empty((3, m.nv))
        derivative = np.empty_like(J)
        link = m.body(body.fixture.mount).id
        mj.mj_jac(m, d, J, None, tip, link)
        mj.mj_jacDot(m, d, derivative, None, tip, link)
        velocity = state.v[-6:-3] - J @ state.v
        radial = normal @ velocity
        curvature = (velocity @ velocity - radial**2) / length
        acceleration = d.qfrc_passive[-6:-3] / body.payload
        bias = normal @ (acceleration - J[:, :6] @ b - derivative @ state.v) + curvature
        row = -normal @ (J[:, 6 : 6 + body.n] + J[:, :6] @ K)
        change = self.destination - self.initial_length
        desired = (
            change * (following - speed) / PERIOD
            + 100 * (self.initial_length + phase * change - length)
            + 18 * (speed * change - radial)
        )
        if body.fixture.damping_Ns_m and phase >= 1:
            # At the end of a force transfer, track K*(goal - length) - D*v.
            # Apply a first-order decay to this local linear approximation.
            # Keep the gap servo for small damping to avoid high gains.
            slope = body.fixture.stiffness_N_m / body.fixture.damping_Ns_m
            if slope < 12.0:
                desired = 14 * (slope * (self.destination - length) - radial) - slope * radial
        return row, desired - bias

    def action(self, i, state):
        phase, speed = self.phase(i)
        _, following = self.phase(i + 1)
        ref = self.start_wxyz.copy()
        inv, error = np.empty(4), np.empty(4)
        mj.mju_quatIntegrate(ref, self.turn, phase)
        mj.mju_negQuat(inv, state.q[3:7])
        mj.mju_mulQuat(error, inv, ref)
        axis, residual = np.empty(3), np.empty(3)
        mj.mju_rotVecQuat(axis, self.turn, error)
        mj.mju_quat2Vel(residual, error, 1.0)
        angular = ((following - speed) / PERIOD + 18 * speed) * axis + 100 * residual - 18 * state.v[3:6]
        body = self.body
        M, f = body.dynamics(state)
        self.base_rhs[:, :-1] = -M[:6, 6:]
        self.base_rhs[:, -1] = f[:6]
        base = np.linalg.solve(M[:6, :6], self.base_rhs)
        K, b = base[:, :-1], base[:, -1]
        H = M[6:, 6:] + M[6:, :6] @ K
        A = K[3:]
        rhs = angular - b[3:]
        if self.force is not None:
            row, control = self.line(state, K, b, phase, speed, following)
            A = np.vstack((A, row))
            rhs = np.r_[rhs, control]
        mode = self.choice.allocation
        if mode == "energy":
            inverse = np.linalg.solve(H, A.T)
        elif mode == "margin":
            q = state.q[7 : 7 + body.n]
            span = np.minimum(body.high - q, q - body.low)
            inverse = np.minimum(np.maximum(span, 0.01), 0.7)[:, None] ** 2 * A.T
        else:
            inverse = A.T
        stop = -10 * state.v[6 : 6 + body.n]
        system = A @ inverse
        if np.linalg.cond(system) > 1e9:
            raise InsufficientEvidence("Insufficient independent attitude axes")
        correction = inverse @ np.linalg.solve(system, rhs - A @ stop)
        if self.choice.energy_percent is not None:
            # Both corrections satisfy the task at this state. Their convex
            # combination redistributes motion only in its null space.
            kinetic = np.linalg.solve(H, A.T)
            projected = A @ kinetic
            if np.linalg.cond(projected) > 1e9:
                raise InsufficientEvidence("Insufficient independent energy axes")
            other = kinetic @ np.linalg.solve(projected, rhs - A @ stop)
            correction += (self.choice.energy_percent / 100) * (other - correction)
        ddq = stop + self.attitude_weight(i) * correction
        ddq = reserve_stops(body, state, A, H, ddq)
        return H @ ddq + M[6:, :6] @ b - f[6:]
