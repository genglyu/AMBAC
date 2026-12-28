"""Finite-rate 6-DOF servo for the shoulder-port test bed.

Translational feedback is inertial, attitude errors are on SO(3). Hold joint
shape while firing. Reallocate after a missing shoulder valve is detected.
"""

import mujoco as mj
import numpy as np
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation

from .omni import READY_OPTIONS, Flight, check_levels
from .omni_map import GUARD, MOUNT, make, stance
from .soles import HOME
from .spatial import Connection, rotation
from .spatial_export import angles
from .verniers import Supply

PERIOD = 0.04
ROUTE = (-0.09, -0.2, -0.06)
AIM = (1.7, -2.1, 3.3)


def priority(lp, F, M):
    """Maximize requested moment first, then force, then minimize propellant."""
    w = np.r_[F, M]
    try:
        return lp.solve(w), 1.0, 1.0
    except ValueError:
        pass
    n = len(lp.ids)
    A = np.pad(lp.A, ((0, 0), (0, 2)))
    W = np.column_stack([lp.W, np.r_[-F, np.zeros(3)], np.r_[np.zeros(3), -M]])
    bounds = [(0, None)] * n + [(0.0, 1.0)] * 2
    scale = np.ones(2)
    for j in (1, 0):
        c = np.zeros(n + 2)
        c[n + j] = -1.0
        res = linprog(c, A, lp.b, W, np.zeros(6), bounds)
        if not res.success:
            raise ArithmeticError(res.message)
        scale[j] = np.clip(res.x[n + j], 0.0, 1.0)
        bounds[n + j] = (scale[j], scale[j])
    return lp.solve(w * np.repeat(scale, 3)), *scale


def ramp(t, T):
    x = np.clip(t / T, 0.0, 1.0)
    return (
        x**3 * (10 + x * (-15 + 6 * x)),
        30 * x * x * (1.0 - x) ** 2 / T,
        60 * x * (1.0 - x) * (1.0 - 2 * x) / (T * T),
    )


class Pilot:
    """Sampled data controller with a zero-order hold at 25 Hz."""

    def __init__(
        self,
        flight,
        vector,
        goal,
        *,
        headroom=0.20,
        tracking=True,
        fault=False,
        settle=3.0,
        detection=1,
        duration=None,
        replan=False,
    ):
        self.mass = flight.rig.mass
        self.delta = np.asarray(vector, float)
        self.origin = flight.center
        self.start = flight.start
        self.rv = (self.start.inv() * goal).as_rotvec()
        self.tracking = tracking
        q = flight.d.qpos[7:].copy()
        self.I = Connection(flight.rig.m).matrices(q[None])[0, :, :3]
        self.geom = flight.rig.geometry(q, extra=GUARD)
        self.healthy = self.geom.allocator(flight.supply)
        self.failed = self.geom.allocator(Supply(side="right"))
        if not 0 <= headroom < 1 or detection < 0 or settle < 0:
            raise ValueError("Invalid control settings")
        self.ticks = max(1, int(np.ceil((duration or self.retime(headroom)) / PERIOD - 1.0e-10)))
        self.fault = int(0.14 * self.ticks) if fault else None
        self.detect = detection
        self.end = self.ticks * PERIOD
        self.join = None
        if replan:
            if not (fault and tracking):
                raise ValueError("No fault detection for rescheduling")
            self.recover(headroom)
        self.count = round((self.end + settle) / PERIOD)
        self.steps = 4 * flight.res
        self.hist = []
        self.u = np.zeros(len(flight.rig.bank.ports))

    def reference(self, t):
        if self.join is None or t < self.join:
            return ramp(t, self.ticks * PERIOD)
        if t >= self.end:
            return 1.0, 0.0, 0.0
        h, v, c, b = self.cubic
        u = t - self.join
        return h + u * (v + u * (c + u * b)), v + u * (2 * c + 3 * b * u), 2 * c + 6 * b * u

    def recover(self, headroom):
        """Splice the surviving-valve schedule at detection, keeping position
        and speed references continuous. Precompute to size the RK4 buffers.
        No command before detection depends on the recovery branch.
        """
        self.join = (self.fault + self.detect) * PERIOD
        h, v, _ = ramp(self.join, self.end)
        for k in range(36):
            ticks = int(np.ceil((self.ticks - self.fault - self.detect) * 1.08**k))
            D = ticks * PERIOD
            if D <= 0.0 or v * D > 3.0 * (1.0 - h):
                break
            self.end = self.join + D
            self.cubic = (h, v, (3 * (1.0 - h) - 2 * v * D) / D**2, (v * D - 2 * (1.0 - h)) / D**3)
            for t in np.linspace(self.join, self.end - 1.0e-6, 51):
                w = np.concatenate(self.demand(*self.reference(t)))
                if np.linalg.norm(w) > 1.0e-8 and self.failed.solve(w, maximum=True)[0] < 1.0 / (
                    1.0 - headroom
                ):
                    break
            else:
                return
        raise ValueError("未找到保留推力余量的故障后轨迹。")

    def demand(self, h, v, a):
        w = self.rv * v
        R = self.start * Rotation.from_rotvec(self.rv * h)
        return (
            R.inv().apply(self.mass * self.delta * a) * 0.001,
            (self.I @ (self.rv * a) + np.cross(w, self.I @ w)) * 0.001,
        )

    def retime(self, headroom):
        # Both inertial and gyroscopic demands scale as the inverse square
        # of the duration. The sample test only initializes the controller.
        k = 0.0
        for t in np.linspace(0.005, 0.995, 101):
            F, M = self.demand(*ramp(t, 1.0))
            w = np.r_[F, M]
            if np.linalg.norm(w) < 1.0e-8:
                continue
            gain = self.healthy.solve(w, maximum=True)[0]
            if gain < 1.0e-9:
                raise ValueError("轨迹不可行，请先展开肢体。")
            k = max(k, 1.0 / gain)
        return np.sqrt(k / (1.0 - headroom))

    def target(self, t, R):
        """Position/velocity at the tick and acceleration at the firing midpoint."""
        h, v, _ = self.reference(t)
        _, _, a = self.reference(t + PERIOD / 2)
        error = R.inv() * self.start * Rotation.from_rotvec(self.rv * h)
        body = error.apply(self.rv)
        return self.delta * h, self.delta * v, self.delta * a, error, body * v, body * a

    def command(self, m, d, step):
        if step % self.steps:
            return self.u
        j = step // self.steps
        if j == self.count:
            self.u = np.zeros_like(self.u)
            return self.u
        t = j * PERIOD
        R = rotation(d.qpos[3:7])
        w = d.qvel[3:6]
        mj.mj_subtreeVel(m, d)
        p, v, acc, error, omega, alpha = self.target(t, R)
        p_err = self.origin + p - d.subtree_com[1]
        v_err = v - d.subtree_linvel[1]
        w_err = omega - w
        if self.tracking:
            # Predict the local orientation at the center of the firing period.
            mid = R * Rotation.from_rotvec(w * PERIOD / 2)
            acc = acc + 16.0 * p_err + 8.0 * v_err
            alpha = alpha - np.cross(w, omega) + 25.0 * error.as_rotvec() + 10.0 * w_err
            F = mid.inv().apply(acc * self.mass) * 0.001
            M = (self.I @ alpha + np.cross(w, self.I @ w)) * 0.001
        else:
            F, M = self.demand(*self.reference(t + PERIOD / 2))
        lost = self.fault is not None and j >= self.fault
        seen = lost and self.tracking and j >= self.fault + self.detect
        lp = self.failed if seen else self.healthy
        u, fscale, mscale = priority(lp, F, M)
        missed = u[-2] if lost else 0.0
        if lost:
            u[-2] = 0.0
        self.u = check_levels(self.geom, lp.supply, u)
        self.hist.append(
            dict(
                t=t,
                failed=lost,
                detected=seen,
                lost_kN=missed,
                position_mm=np.linalg.norm(p_err) * 1000,
                angle_deg=np.rad2deg(error.magnitude()),
                v_error=np.linalg.norm(v_err),
                rate_error=np.rad2deg(np.linalg.norm(w_err)),
                force_fraction=fscale,
                moment_fraction=mscale,
                force=F.tolist(),
                moment=M.tolist(),
                actual_force=(self.geom.force @ u).tolist(),
                actual_moment=(self.geom.moment @ u).tolist(),
                levels=u.tolist(),
            )
        )
        return self.u


def guided(
    name="standby",
    vector=ROUTE,
    aim=AIM,
    *,
    tracking=True,
    fault=False,
    start=None,
    resolution=1,
    strict=True,
    controller=Pilot,
    mount="arm",
    warm=True,
    **options,
):
    if mount not in MOUNT or (fault and mount not in ("arm", "collar")):
        raise ValueError("Invalid pilot mount or fault combination")
    rig, supply = make(mount)
    q, prep = stance(rig, name)
    if not warm and name not in READY_OPTIONS:
        raise ValueError("该对照仅适用于已摆好姿势的起点。")
    prepare = not warm and prep is not None
    flight = Flight(rig, supply, HOME if prepare else q, start, resolution)
    if prepare:
        flight.phase("prepare", prep.timing()["seconds"], curve=prep.trajectory)
    wait = flight.d.time
    turn = aim if isinstance(aim, Rotation) else Rotation.from_euler("ZYX", aim, degrees=True)
    goal = flight.start * turn
    pilot = controller(flight, vector, goal, tracking=tracking, fault=fault, **options)
    flight.phase(
        "guided" if tracking else "planned",
        pilot.count * PERIOD,
        law=pilot,
        steps=pilot.steps * pilot.count,
        check_motion=True,
    )
    flight.finish(
        goal, np.asarray(vector), pointing=turn.magnitude() < 1.0e-10, strict=strict and tracking
    )
    log = flight.feedback = pilot.hist
    for item in log:
        item["t"] += wait
    flight.stats.update(
        stance=name,
        mount=mount,
        kind="feedback" if tracking else "open",
        warm=warm,
        prep_s=wait,
        rotation_deg=float(np.rad2deg(turn.magnitude())),
        goal_zyx=angles(goal),
        tracking=tracking,
        fault=fault,
        period_s=PERIOD,
        fault_s=wait + pilot.fault * PERIOD if fault else None,
        route_s=pilot.end,
        nominal_s=pilot.ticks * PERIOD,
        replan=pilot.join is not None,
        detection_s=pilot.detect * PERIOD if tracking and fault else None,
        lost_Ns=sum(x["lost_kN"] for x in log) * 1000 * PERIOD,
        force_min=min(x["force_fraction"] for x in log),
        moment_min=min(x["moment_fraction"] for x in log),
        clipped=sum(min(x["force_fraction"], x["moment_fraction"]) < 0.999999 for x in log),
        error_mm=max(x["position_mm"] for x in log),
        error_deg=max(x["angle_deg"] for x in log),
    )
    return flight
