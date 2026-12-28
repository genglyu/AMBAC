"""Accept a new translation and rotation request after both hands are free.

The initial mission is unchanged up to the activation tick. A request can
replace the terminal boundary during a common dwell or powered return.
Requests outside this window are deferred, never applied to a ballistic hand.
"""

from copy import copy
from dataclasses import asdict, dataclass
from time import perf_counter

import numpy as np
from scipy.interpolate import BPoly
from scipy.spatial.transform import Rotation

from .common import D2R
from .flight import PERIOD
from .ms_lines import return_envelope
from .ms_reel import cross, smooth
from .ms_rendezvous import Frame, Moving, ballistic, body_rates, curves, evaluate, rotation_boundary


@dataclass(frozen=True)
class Change:
    request_s: float = 20.24
    activate_s: float = 20.8
    second_v: tuple = (-0.48, -0.94, 0.51)
    final_rate: tuple = (-0.16, -0.35, 0.56)
    trim_deg: tuple = (-2.0, 2.0, -4.0)
    update_hands: bool = True
    turn_spread: float | None = None
    finish_s: float | None = None
    settle_s: float | None = None
    delay_s: float = 0.0
    via_s: float | None = None
    via: tuple | None = None

    def record(self):
        order = asdict(self)
        if self.finish_s is None:
            order.pop("finish_s")
        if self.settle_s is None:
            order.pop("settle_s")
        if not self.delay_s:
            order.pop("delay_s")
        if self.via_s is None:
            order.pop("via_s")
            order.pop("via")
        return order

    def __post_init__(self):
        for vec in (self.second_v, self.final_rate, self.trim_deg):
            if not isinstance(vec, (tuple, list)) or len(vec) != 3:
                raise ValueError("Expected a 3-vector for new command")
        if any(
            isinstance(x, bool) or not isinstance(x, (float, int)) or not np.isfinite(x)
            for x in (self.request_s, self.activate_s, *self.second_v, *self.final_rate, *self.trim_deg)
        ):
            raise ValueError("Expected finite command parameters")
        when = self.via_s
        if when is not None or self.via is not None:
            if (
                not self.update_hands
                or self.settle_s is not None
                or isinstance(when, bool)
                or not isinstance(when, (float, int))
                or not np.isfinite(when)
                or when <= self.activate_s
                or abs(when / PERIOD - round(when / PERIOD)) > 1.0e-7
                or not isinstance(self.via, (list, tuple))
                or len(self.via) != 2
                or any(
                    not isinstance(x, (list, tuple))
                    or len(x) != 3
                    or any(
                        isinstance(y, bool) or not isinstance(y, (float, int)) or not np.isfinite(y)
                        for y in x
                    )
                    for x in self.via
                )
            ):
                raise ValueError("Supply a timed pair of 3-D waypoints for relative guidance")
        if self.turn_spread is not None and (
            isinstance(self.turn_spread, bool)
            or not isinstance(self.turn_spread, (int, float))
            or not 0.0 <= self.turn_spread <= 35.0
        ):
            raise ValueError("Bad temporary vane spread")
        delay = self.delay_s
        if (
            isinstance(delay, bool)
            or not isinstance(delay, (float, int))
            or not np.isfinite(delay)
            or delay < 0.0
            or abs(delay / PERIOD - round(delay / PERIOD)) > 1.0e-7
            or (delay > 0.0 and not self.update_hands)
        ):
            raise ValueError("Delay both hand schedules together on the controller clock")
        settle = self.settle_s
        if settle is not None and (
            not self.update_hands
            or isinstance(settle, bool)
            or not isinstance(settle, (int, float))
            or not np.isfinite(settle)
            or settle < 0.0
        ):
            raise ValueError("Inertial guidance requires a hand update and a nonnegative settling time")
        end = self.finish_s
        if end is not None and (
            isinstance(end, bool)
            or not isinstance(end, (int, float))
            or not np.isfinite(end)
            or end <= self.activate_s
            or abs(end / PERIOD - round(end / PERIOD)) > 1.0e-7
        ):
            raise ValueError("Use a finish time on the clock after activation")
        if type(self.update_hands) is not bool:
            raise ValueError("Expected a boolean update flag")
        if not 0.0 <= self.request_s < self.activate_s or any(
            abs(t / PERIOD - round(t / PERIOD)) > 1.0e-7 for t in (self.request_s, self.activate_s)
        ):
            raise ValueError("Use increasing times on the controller clock")


class Splice:
    def __init__(self, sim, change):
        self.parent = sim.path
        self.start = self.parent.start
        self.begin = b = change.activate_s
        nominal = sim.task.knots[-1]
        self.end = e = change.finish_s if change.finish_s is not None else nominal
        self.origin = x = self.parent(b)
        # Match the incoming spatial velocity and acceleration in body
        # coordinates. The terminal spin is constant after the join.
        zero = np.zeros(3)
        self.omega = D2R * np.array(change.final_rate)
        self.last = (
            self.parent(nominal).R @ Rotation.from_rotvec(D2R * np.array(change.trim_deg)).as_matrix()
        )
        delta = Rotation.from_matrix(x.R.T @ self.last).as_rotvec()
        self.angular = curves(
            [b, e], [rotation_boundary(zero, x.w, x.alpha), rotation_boundary(delta, self.omega, zero)]
        )
        avg = np.mean([h.direction for h in sim.hands], axis=0)
        self.tail_a = (
            2
            * np.mean([h.cfg.arrival for h in sim.hands])
            * self.last
            @ Rotation.from_rotvec(16 * self.omega).as_matrix()
            @ cross(self.omega, avg)
        )
        self.v = BPoly.from_derivatives(
            [b, e], [[x.v, x.a, self.parent.v(b, nu=2)], [change.second_v, self.tail_a, zero]]
        )
        self.p = self.v.antiderivative()
        self.a = self.v.derivative()

    def __call__(self, t):
        if t < self.begin:
            return self.parent(t)
        u = min(t, self.end)
        h = t - u
        if h > 0.0:
            w = self.omega
            alpha = np.zeros(3)
            R = self.last @ Rotation.from_rotvec(h * w).as_matrix()
        else:
            r, v, a = evaluate(self.angular, u)
            w, alpha = body_rates(r, v, a)
            R = self.origin.R @ Rotation.from_rotvec(r).as_matrix()
        v = self.v(u)
        return Frame(
            self.origin.p + self.p(u) + h * v + 0.5 * h * h * self.tail_a,
            v + h * self.tail_a,
            self.a(u),
            R,
            w,
            alpha,
        )


class Bridge:
    """Join two instantaneous hand frames in inertial space.

    Tether reactions and actual state still evolve via coupled dynamics.
    Near the socket, restore relative guidance ahead of valve closure.
    """

    def __init__(self, plan, path, settle):
        self.begin = a = max(plan.retract, path.begin)
        self.end = b = plan.end - settle
        m, q = [plan.reference_frame(t, path(t)) for t in (a, b)]
        self.origin = m.R
        self.pos = curves([a, b], [[i.p, i.v, i.a] for i in (m, q)])
        delta = Rotation.from_matrix(m.R.T @ q.R).as_rotvec()
        self.rot = curves(
            [a, b],
            [
                rotation_boundary(np.zeros(3), m.w, m.alpha),
                rotation_boundary(delta, q.w, q.alpha),
            ],
        )

    def __call__(self, t):
        r, v, a = evaluate(self.rot, t)
        return Frame(
            *evaluate(self.pos, t),
            self.origin @ Rotation.from_rotvec(r).as_matrix(),
            *body_rates(r, v, a),
        )


def amend(h, path, settle=None, delay=0.0, via=None):
    # New guide only. The hand state, reel and valve history are untouched.
    plan = copy(h.route)
    plan.path = path
    plan.end += delay
    plan.align += delay
    plan.intercept, terminal, angular = ballistic(h, path, plan.end)
    zero = np.zeros(3)
    times = [plan.retract, plan.end]
    translation = [[plan.station, zero, zero], terminal]
    steering = [[zero, zero, zero], angular]
    if path.begin > plan.retract + 1.0e-8:
        # Keep position, relative velocity and acceleration at the *future*
        # switch. The incoming rotation vector and both derivatives are
        # continuous too, so the angular rates in the inertial frame match.
        times.insert(1, path.begin)
        translation.insert(1, evaluate(plan.inbound, path.begin))
        steering.insert(1, evaluate(plan.correction, path.begin))
    if via is not None:
        when, point = via
        times.insert(-1, when)
        translation.insert(-1, [plan.arm + plan.basis @ point, zero, zero])
        steering.insert(-1, [zero, zero, zero])
    plan.inbound = curves(times, translation)
    plan.correction = curves(times, steering)
    plan.dark = terminal
    plan.target = terminal[0] - plan.arm
    if settle is not None:
        plan.bridge = Bridge(plan, path, settle)
    return plan


class Redirect(Moving):
    def __init__(self, task, dt, cfg, change):
        super().__init__(task, dt, cfg)
        if task.guide != "intercept":
            raise ValueError("Amend the predictive controller only")
        try:
            self.change_order = Change(**change)
        except TypeError as e:
            raise ValueError("Invalid change fields") from e
        self.command = dict(order=self.change_order.record(), status="pending")
        if self.change_order.turn_spread is None:
            self.command["order"].pop("turn_spread")
        elif self.change_order.turn_spread > cfg.gimbal:
            raise ValueError("New spread exceeds the hardware limit")
        self.revision = None
        self.screen = None

    def prepare(self):
        c = self.change_order
        opening = max(h.route.hold for h in self.hands)
        cutoff = min(h.route.end for h in self.hands)
        close = min(self.task.knots[-1], cutoff)
        if (
            c.request_s < opening - 1.0e-7
            or c.activate_s >= close - 1.0e-7
            or ((c.finish_s or self.task.knots[-1]) > cutoff + c.delay_s + 1.0e-7)
            or (
                c.via_s is not None
                and (
                    c.via_s >= cutoff + c.delay_s - 1.0e-7
                    or c.via_s <= max(h.route.retract for h in self.hands) + 1.0e-7
                )
            )
            or (
                c.settle_s is not None
                and any(
                    max(c.activate_s, h.route.retract) >= h.route.end + c.delay_s - c.settle_s - 1.0e-7
                    for h in self.hands
                )
            )
        ):
            self.command["status"] = "deferred"
            return
        path = Splice(self, c)
        routes = [
            amend(h, path, c.settle_s, c.delay_s, None if c.via is None else (c.via_s, c.via[i]))
            if c.update_hands
            else h.route
            for i, h in enumerate(self.hands)
        ]
        if c.via_s is not None:
            self.screen = return_envelope(self.hands, routes, c.activate_s)
            if not self.screen["ok"]:
                self.command.update(status="deferred", blocked_reference=self.screen)
                return
        if c.finish_s is not None:
            self.command["goal_deadline_s"] = path.end
        if c.delay_s:
            self.command["new_cutoff_s"] = {
                h.side: route.end for h, route in zip(self.hands, routes, strict=True)
            }
        if c.settle_s is not None:
            self.command["inertial_s"] = {
                h.side: [route.bridge.begin, route.bridge.end]
                for h, route in zip(self.hands, routes, strict=True)
            }
        if any(c.activate_s >= h.route.retract for h in self.hands):
            self.command["returning"] = [h.side for h in self.hands if c.activate_s >= h.route.retract]
        self.command.update(
            status="prepared",
            delta_cutoff_m=[
                float(np.linalg.norm(route.target - h.route.target))
                for route, h in zip(routes, self.hands, strict=True)
            ],
            tail_a=path.tail_a.tolist(),
        )
        self.revision = path, routes

    def control(self, t, sensors):
        c = self.change_order
        if abs(t - c.request_s) < 1.0e-7:
            then = perf_counter()
            self.prepare()
            self.command["plan_ms"] = 1000.0 * (perf_counter() - then)
        if self.revision and abs(t - c.activate_s) < 1.0e-7:
            self.path, routes = self.revision
            for h, route in zip(self.hands, routes, strict=True):
                h.route = route
            self.route = routes[0]
            self.command.update(status="active", effective_s=t)
        if c.turn_spread is not None and self.command["status"] == "active":
            # Keep the vane schedule independent of any change to the
            # carrier deadline. Ramp down around the *original* heading.
            a = smooth((t - c.activate_s) / 1.2) * smooth((self.task.knots[-1] + 1.0 - t) / 2.0)
            for hand in self.hands:
                hand.jet.set_spread(self.cfg.spread + a * (c.turn_spread - self.cfg.spread))
        super().control(t, sensors)
