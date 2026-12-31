"""Independent closed-loop MuJoCo rollout of the measured-state controller."""

import argparse
import json
from copy import copy
from dataclasses import dataclass
from pathlib import Path
from time import perf_counter

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..dynamics import motor_effort
from ..simulate import _CALLBACK_LOCK
from .build import write
from .common import D2R, G0, ISP
from .condition import number
from .contact import Ledger
from .control.gate import ControlError, Journal, record_rejection
from .control.model import NoSolution, Snapshot, measured_momentum, performance
from .control.platform import Execution
from .control.skills import feedback_step
from .feedback import Feedback
from .fleet import save_reference
from .flight import HOLD, PERIOD


class InnerLoop:
    """Steer the physical hinges with inverse-dynamics torque at RK4 stages.
    Hold the valve loads and desired joint acceleration over one feedback tick.
    """

    def __init__(self, r, *, physical=False, emergency=False, plume_load=None, saturate_torque=False):
        self.r = r
        self.M = np.empty_like(r.M)
        self.free = np.r_[np.arange(6), 6 + np.flatnonzero(r.passive)]
        self.driven = np.flatnonzero(~r.passive)
        self.contact = Ledger(r) if physical else None
        self.emergency = emergency
        self.powered = True
        self.overspeed_until = 0.0
        self.bearing_work = 0.0
        self.limit_history = None
        self.constrained_step = False
        self.unforced_growth = 0.0
        self.contact_growth = 0.0
        self.integral = np.zeros(10)
        self.plume_load = plume_load
        self.transferred = np.zeros(6)
        self.stage = 0
        self.torque_peak = 0.0
        self.period = PERIOD
        self.saturate = saturate_torque
        self.request_peak = 0.0
        self.saturated_s = 0.0
        self.limit_duty = np.zeros(r.m.nu)
        self.rate_peak = 0.0
        self.power_peak = 0.0
        self.dt_weights = np.array([1.0, 2.0, 2.0, 1.0]) / 6
        self.lo, self.hi = r.range

    def effort(self, m, d):
        if len(self.free) == 6:
            return motor_effort(m, d, self.cmd.ddq, self.M)
        # Eliminate the base AND all disconnected axes. No servo tries to
        # attain the QP forecast for an unpowered hinge between observations.
        mj.mj_fullM(m, d, self.M)
        free = self.free
        driven = self.driven + 6
        load = (
            self.M[:, driven] @ self.cmd.ddq[self.driven] + d.qfrc_bias - d.qfrc_passive - d.qfrc_applied
        )
        acceleration = np.linalg.solve(self.M[np.ix_(free, free)], -load[free])
        tau = np.zeros(m.nu)
        tau[self.driven] = load[driven] + self.M[np.ix_(driven, free)] @ acceleration
        return tau

    def __call__(self, m, d):
        r = self.r
        if self.powered:
            if r.swivel:
                r.swivel.set_at(np.clip((d.time - self.tick_s) / self.period, 0.0, 1.0))
            p, F = r.fire(d, self.cmd.levels)
            # Feed-forward contains applied jet loads but never the unknown
            # contact reaction. It cannot undo the collision constraint.
            tau = self.effort(m, d)
        else:
            tau = np.zeros(m.nu)
        if self.saturate and self.powered:
            # An initially overspeed limb can make the inverse-dynamics
            # target infeasible between feedback ticks. Limit the applied
            # torque at each RK stage and let the real acceleration depart
            # from the request. The next measurement closes the loop.
            fraction = abs(tau) / r.effort
            self.request_peak = max(self.request_peak, float(np.max(fraction, initial=0.0)))
            limited = fraction > 1.0
            if np.any(limited):
                weight = self.dt_weights[self.stage] * m.opt.timestep
                self.saturated_s += weight
                self.limit_duty[limited] += weight
                tau = np.clip(tau, -r.effort, r.effort)
        d.ctrl[:] = tau
        self.torque_peak = max(self.torque_peak, np.max(abs(tau) / r.effort, initial=0.0))
        if self.emergency:
            self.constrained_step |= bool(d.nefc)
        else:
            self.rate_peak = max(self.rate_peak, np.max(abs(d.qvel[6:]) / r.speed, initial=0.0))
        if self.torque_peak > 1.00001 or (not self.emergency and self.rate_peak > 1.00001):
            raise NoSolution(
                f"In-flight motor overload at {d.time} s, torque {self.torque_peak}, rate {self.rate_peak}"
            )
        guard = 0.02 if self.contact is not None else 1e-7
        if np.any(d.qpos[7:] > self.hi + guard) or np.any(d.qpos[7:] < self.lo - guard):
            raise NoSolution("Hit a joint stop")
        watts = tau * d.qvel[6:]
        self.power_peak = max(self.power_peak, np.maximum(watts, 0).sum())
        h = self.dt_weights[self.stage] * m.opt.timestep
        if self.powered and self.plume_load is not None:
            # The motor targets were computed before this unmeasured load.
            # Apply the intercepted momentum to its actual link, leaving
            # the billed valve impulse and the commanded thrust unchanged.
            secondary = self.plume_load(r, d, self.cmd.levels, p, F, h)
            if secondary is not None:
                body, point, load = secondary
                mj.mj_applyFT(m, d, load, r.zeros, point, body, d.qfrc_applied)
                increment = h * np.r_[load, np.cross(point - d.subtree_com[1], load)]
                self.transferred += increment
                self.integral[:6] += increment
        self.bearing_work += h * float(d.qfrc_passive @ d.qvel)
        if d.nefc and self.contact is not None:
            # The control callback precedes MuJoCo's constraint pass. Evaluate
            # this exact RK4 stage for telemetry. mj_step then evaluates the
            # dynamics normally with identical inputs and integrates it once.
            mj.mj_fwdActuation(m, d)
            mj.mj_fwdAcceleration(m, d)
            mj.mj_fwdConstraint(m, d)
            self.contact.collect(d, h)
        if not self.powered:
            self.stage += 1
            return
        self.integral[:3] += h * F.sum(0)
        self.integral[3:6] += h * np.cross(p - d.subtree_com[1], F).sum(0)
        self.integral[6] += h * watts.sum()
        self.integral[7] += h * np.maximum(watts, 0.0).sum()
        self.integral[8] += h * (d.qfrc_applied @ d.qvel)
        self.integral[9] += h * self.cmd.levels.sum()
        if not self.stage:
            self.torque = tau.copy()
        self.stage += 1

    def accepted_rates(self, speeds, time, constrained):
        """Watch the accepted sequence, including internal contact substeps.

        RK4's k2 and k3 both estimate the *same* midpoint. In particular
        under saturation their difference is not an increase over time.
        Carry a running minimum so accumulated small increments cannot evade
        the tolerance. A physical constraint impulse starts a fresh bound.
        """
        peak = float(np.max(speeds, initial=0.0))
        self.rate_peak = max(self.rate_peak, peak)
        if peak > 1.00001:
            self.overspeed_until = float(time)
        if self.limit_history is not None:
            growth = float(np.max(speeds - self.limit_history, initial=0.0))
            if constrained:
                self.contact_growth = max(self.contact_growth, growth)
            else:
                self.unforced_growth = max(self.unforced_growth, growth)
                if growth > 1.0e-5:
                    raise NoSolution("Unforced increase of overspeed")
        limit = np.maximum(1.0, speeds)
        if self.limit_history is None or constrained:
            self.limit_history = limit
        else:
            np.minimum(self.limit_history, limit, out=self.limit_history)

    def advance(self, d, dt):
        m = self.r.m
        count = self.contact.subdivisions(d, dt) if self.contact else 1
        if count > 1:
            self.contact.refined += count
        m.opt.timestep = dt / count
        if self.emergency and self.limit_history is None:
            self.accepted_rates(abs(d.qvel[6:]) / self.r.speed, d.time, False)
        try:
            for j in range(count):
                self.stage = 0
                self.constrained_step = False
                mj.mj_step(m, d)
                if self.stage != 4:
                    raise AssertionError("Expected four RK4 stages")
                if self.emergency:
                    self.accepted_rates(abs(d.qvel[6:]) / self.r.speed, d.time, self.constrained_step)
                if j == 0 and self.powered:
                    torque = self.torque
        finally:
            m.opt.timestep = dt
        return torque if self.powered else None


@dataclass
class Rollout:
    series: dict
    report: dict
    command_times_ms: list
    xml: str
    execution: Journal | None = None

    def save(self, folder):
        folder = Path(folder)
        folder.mkdir(exist_ok=True, parents=True)
        save_reference(folder, self.report["request"], self.xml)
        write(folder / "feedback.json", self.report)
        write(folder / "request.json", self.report["request"])
        write(folder / "next_state.json", self.report["next_state"])
        np.savez_compressed(folder / "flight.npz", **self.series)
        np.savetxt(folder / "tick_ms.csv", self.command_times_ms, header="ms", comments="")
        if self.execution:
            self.execution.save(
                folder,
                artifacts=(
                    "request.json",
                    "feedback.json",
                    "flight.npz",
                    "model.json",
                    "next_state.json",
                ),
            )


def quiet(qvel, velocity, error):
    return (
        np.linalg.norm(qvel[3:6]) / D2R < 0.00014
        and np.linalg.norm(velocity) < 0.000003
        and np.max(abs(qvel[6:]), initial=0.0) / D2R < 0.00015
        and error < 0.00038
    )


@dataclass(frozen=True)
class Scenario:
    resolution: int
    timeout: float
    cutoff: float | None
    delay: float
    events: tuple

    @classmethod
    def read(cls, ctrl, resolution, timeout, cut_at, main_delay_s, disable):
        if disable is not None and not isinstance(disable, dict):
            raise ValueError("Expected an object mapping times to failed valves")
        if type(resolution) is not int or resolution < 1:
            raise ValueError("resolution must be a positive integer")
        period = ctrl.period
        timeout = min(number(timeout, "timeout", period), ctrl.req.bounds.get("time_s", np.inf))
        if cut_at is not None:
            cut_at = number(cut_at, "cut_at", 0, timeout)
            if abs(cut_at / period - round(cut_at / period)) > 1.0e-7:
                raise ValueError("Cutoff must be a valve tick")
        r = ctrl.rig
        delay = number(main_delay_s, "main_delay_s", 0.0)
        switches = []
        for when, names in (disable or {}).items():
            t = number(float(when), "fault time", 0)
            if abs(t / period - round(t / period)) > 1e-7:
                raise ValueError("Valve failure must be on a control tick")
            if not isinstance(names, (tuple, list)) or not names or not set(names) <= set(r.names):
                raise ValueError("Expected a list of valves on the surviving craft")
            switches.append((t, list(names)))
        switches.sort(key=lambda event: event[0])
        return cls(resolution, timeout, cut_at, delay, tuple(switches))


def rollout(
    job,
    *,
    resolution=1,
    timeout=45.0,
    trace=None,
    cut_at=None,
    disable=None,
    main_delay_s=0.0,
    plume_load=None,
    supervision=None,
):
    """Simulate the tracking loop, followed by an unpowered hold.

    main_delay_s inhibits main valves through an initial preparation
    interval, rounded up to a valve tick. It cannot re-enable a failed jet.
    disable maps times on the outer-loop clock to lists of failed valves.
    Each failure persists in the exported terminal state. No failure is
    communicated to step() before its first affected tick.
    The optional plume_load computes a secondary force on a link at each
    RK4 stage. force and moment remain valve-only, integrals include the
    secondary reaction, and plume_transfer isolates its impulse.
    """
    ctrl = Feedback(job)
    scenario = Scenario.read(ctrl, resolution, timeout, cut_at, main_delay_s, disable)
    execution = Execution(
        ctrl.req,
        ctrl.rig,
        "feedback-" + ctrl.req.self_contact,
        scenario.timeout,
        supervision=supervision,
        resolution=resolution,
        main_delay_s=scenario.delay,
        failures=[dict(time_s=t, valves=v) for t, v in scenario.events],
        cutoff_s=scenario.cutoff,
        external_plume_load=plume_load is not None,
    )
    with execution.run():
        result = _integrate(ctrl, scenario, trace, plume_load, execution)
        result.report["weftlark"] = execution.verify(result.series, result.report)
        result.execution = execution.journal
        return result


def predict(
    job,
    *,
    resolution=1,
    timeout=45.0,
    trace=None,
    cut_at=None,
    disable=None,
    main_delay_s=0.0,
    plume_load=None,
):
    """Numerical model for planner trials and refinement. No grant, device or receipts."""
    ctrl = Feedback(job)
    scenario = Scenario.read(ctrl, resolution, timeout, cut_at, main_delay_s, disable)
    return _integrate(ctrl, scenario, trace, plume_load)


def _integrate(ctrl, scenario, trace, plume_load, execution=None):
    resolution, timeout, cut_at, delay = (
        scenario.resolution,
        scenario.timeout,
        scenario.cutoff,
        scenario.delay,
    )
    r, req, period = ctrl.rig, ctrl.req, ctrl.period
    first_tick = int(np.ceil(delay / period - 1.0e-10))
    waiting = {n for n, on in zip(r.names, r.main, strict=True) if on}
    begin = perf_counter()
    m = r.m
    d = mj.MjData(m)
    ctrl.start.load(m, d)
    stride = round(period / 0.01) * resolution
    m.opt.timestep = dt = period / stride
    limit = int(np.floor(timeout / period + 1e-8)) * stride
    coast = round(HOLD / dt)
    n = limit + coast + 1
    motor = InnerLoop(
        r,
        physical=req.self_contact == "allow",
        emergency=req.emergency,
        plume_load=plume_load,
        saturate_torque=req.saturate_torque,
    )
    motor.period = period
    z = {
        k: np.zeros((n, cols))
        for k, cols in (
            ("qpos", m.nq),
            ("qvel", m.nv),
            ("com", 3),
            ("velocity", 3),
            ("H", 3),
            ("u", r.ng),
            ("tau", m.nu),
            ("integrals", 10),
            ("ddq", m.nu),
            ("force", 3),
            ("moment", 3),
        )
    }
    z.update(t=np.arange(n) * dt, error=np.empty(n), energy=np.empty(n))
    if r.swivel:
        z["gimbal"] = np.empty((n, len(r.swivel.ids), 3))
        z["lip"] = np.empty_like(z["gimbal"])
        # Distinguish these local directions from legacy vector histories.
        z["steer_deploy"] = np.full(n, r.swivel.deploy, bool)
    if req.plume_used is not None:
        z["edge_used"] = np.empty((n, 2))
    if plume_load is not None:
        z["plume_transfer"] = np.zeros((n, 6))
    z.update(contact_Ns=np.zeros(n), contact_work_J=np.zeros(n), bearing_work_J=np.zeros(n))
    timings = []
    touch_history = {}
    cut = None
    switches = list(scenario.events)
    if switches:
        # Record the fault history separately from valve commands. A zero
        # command alone cannot distinguish healthy idle valves from a loss.
        z["failed"] = np.zeros((n, r.ng), bool)
        for when, names in switches:
            z["failed"][round(when / dt) :, np.isin(r.names, names)] = True
    events = list(switches)
    off = set()
    with _CALLBACK_LOCK:
        prior = mj.get_mjcb_control()
        try:
            mj.set_mjcb_control(motor)
            for i in range(n):
                mj.mj_fwdPosition(m, d)
                mj.mj_fwdVelocity(m, d)
                mj.mj_subtreeVel(m, d)
                z["qpos"][i] = d.qpos
                z["qvel"][i] = d.qvel
                z["com"][i] = d.subtree_com[1]
                z["velocity"][i] = v = d.subtree_linvel[1]
                z["H"][i] = d.subtree_angmom[1]
                z["integrals"][i] = motor.integral
                if plume_load is not None:
                    z["plume_transfer"][i] = motor.transferred
                if ctrl.budget:
                    # If resumed between ticks reserve the full current tick.
                    z["edge_used"][i] = ctrl.budget.seconds, ctrl.budget.full
                elif req.plume_used is not None:
                    z["edge_used"][i] = req.plume_used["jet_s"], req.plume_used["full_s"]
                z["bearing_work_J"][i] = motor.bearing_work
                if motor.contact is not None:
                    z["contact_Ns"][i] = motor.contact.normal
                    z["contact_work_J"][i] = motor.contact.work
                mj.mj_fullM(m, d, motor.M)
                z["energy"][i] = 0.5 * d.qvel @ motor.M @ d.qvel
                R = Rotation.from_quat(d.qpos[3:7], scalar_first=True)
                z["error"][i] = err = (req.target.inv() * R).magnitude() / D2R
                if i % stride == 0:
                    while switches and i * dt >= switches[0][0] - 1.0e-8:
                        off.update(switches.pop(0)[1])
                if cut is None and i % stride == 0:
                    disabled = off | waiting if i < first_tick * stride else off
                    touches = ()
                    if motor.contact and req.contact_response != "natural":
                        # Keep touched pairs until the end of this recovery.
                        # Only a gap below 10 cm triggers the release damper.
                        touches = [
                            (e["geom1"], e["geom2"])
                            for e in motor.contact.recent.values()
                            if req.contact_response == "separate" or d.time - e["end_s"] < 0.48
                        ]
                    if execution:
                        execution.boundary(d.time)
                        frame = execution.observe(d, disabled=disabled, touches=touches, feedback=True)
                    ready = not execution or frame is not None
                    if ready and trace is not None and trace(i * dt, copy(d), v.copy(), err) is False:
                        raise NoSolution("Observer stopped")
                    stop = ready and (
                        quiet(d.qvel, v, err) if cut_at is None else i * dt >= cut_at - 1e-8
                    )
                    if stop and cut_at is None and motor.contact is not None and d.ncon:
                        # Zero measured velocity at peak compression need not
                        # be equilibrium. Allow the stored contact to unload.
                        stop = min(c.dist for c in d.contact) >= -1e-6
                    if stop and req.closed and cut_at is None:
                        stop = np.max(abs(d.qpos[7:] - req.craft.q), initial=0.0) < 0.0005 * D2R
                    if stop or not ready:
                        if stop:
                            cut = i
                            if execution:
                                execution.finish()
                        elif i >= limit:
                            raise NoSolution("Timeout waiting for observation")
                        # Waiting is an actual unpowered interval. Keep gravity,
                        # contact and hinge dynamics, discard the last command.
                        motor.powered = False
                        d.ctrl.fill(0)
                        d.qfrc_applied.fill(0)
                        d.xfrc_applied.fill(0)
                    elif i >= limit:
                        raise NoSolution(
                            f"Timeout, error {err:.4g} deg, spin {np.linalg.norm(d.qvel[3:6]) / D2R:.4g} deg/s, speed {np.linalg.norm(v):.4g} m/s, joint rate {np.linalg.norm(d.qvel[6:]) / D2R:.4g} deg/s"
                        )
                    else:
                        if touches:
                            touch_history[str(i // stride)] = touches
                        if execution:
                            cmd, cost_ms = feedback_step(ctrl, execution, frame)
                        else:
                            cmd = ctrl.step(
                                d.qpos[7:],
                                d.qvel[6:],
                                R,
                                d.qvel[3:6],
                                v + req.cruise,
                                disabled=disabled,
                                touches=touches,
                            )
                            cost_ms = cmd.ms
                        motor.cmd = cmd
                        motor.powered = True
                        motor.tick_s = d.time
                        timings.append(cost_ms)
                if r.swivel:
                    axes = r.swivel.set_at(i % stride / stride if motor.powered else 1.0)
                    z["gimbal"][i] = axes
                    z["lip"][i] = r.swivel.sites(axes)
                if motor.powered:
                    z["u"][i] = cmd.levels
                    z["ddq"][i] = cmd.ddq
                    F = r.axes(d) * cmd.levels[:, None]
                    z["force"][i] = F.sum(0)
                    z["moment"][i] = np.cross(r.points(d) - d.subtree_com[1], F).sum(0)
                elif cut is not None and i == cut + coast:
                    break
                torque = motor.advance(d, dt)
                if motor.powered:
                    z["tau"][i] = torque
            if np.any(d.warning.number):
                raise ArithmeticError("MuJoCo warning")
        finally:
            mj.set_mjcb_control(prior)
    z = {k: a[: cut + coast + 1].copy() for k, a in z.items()}
    if not all(np.isfinite(v).all() for v in z.values()):
        raise ArithmeticError("Nonfinite rollout")
    if z["tau"][:, r.passive].any():
        raise AssertionError("Disabled hinge was powered")
    if z["u"][cut:].any() or z["tau"][cut:].any():
        raise AssertionError("Powered coast")
    fire = z["u"] > 1.0e-7
    fire[1:] |= fire[:-1].copy()
    geometry = {}
    if r.swivel:
        geometry = {
            field: {int(j): z[name][:, a] for a, j in enumerate(r.swivel.ids)}
            for field, name in (("steering", "gimbal"), ("sites", "lip"))
        }
    if ctrl.budget:
        from .plume import Exposure

        exposure = Exposure(z["t"], req.plume_used)
        geometry["exposure"] = (exposure, z["u"], r.caps)
    geom = req.craft.audit(z["qpos"][:, 7:], fire, **geometry)
    edge = exposure.report() if ctrl.budget else None
    if (geom["plume"] and not (edge and edge["brief_ok"])) or (geom["body"] and motor.contact is None):
        raise NoSolution(f"Geometry {geom}")

    def maxnorm(a):
        return float(np.max(np.linalg.norm(a, axis=1)))

    I = z["integrals"]
    P = maxnorm(r.mass * (z["velocity"] - z["velocity"][0]) - I[:, :3])
    H = maxnorm(z["H"] - z["H"][0] - I[:, 3:6])
    E = float(
        np.max(
            abs(
                z["energy"]
                - z["energy"][0]
                - I[:, 6]
                - I[:, 8]
                - z["contact_work_J"]
                - z["bearing_work_J"]
            )
        )
    )
    omega = maxnorm(z["qvel"][cut:, 3:6]) / D2R
    drift = float(np.max(abs(z["qpos"][cut:, 7:] - z["qpos"][cut, 7:]), initial=0.0)) / D2R
    distance = maxnorm(z["com"][cut:] - z["com"][cut])
    speed = maxnorm(z["velocity"][cut:])
    error = float(z["error"][cut:].max())
    release_failed = max(omega, drift, error) > 0.001 or distance > 0.0001 or speed > 1.0e-5
    if release_failed or max(P, H) > 0.002:
        if execution:
            # Preserve the failed task verdict even though the native solver
            # cannot return a successful Rollout. The integrator uses the
            # translating frame until the final world-frame export.
            execution.failed_coast(z, cut * dt, dt, torque_frac=float(motor.torque_peak))
        if release_failed:
            raise NoSolution(f"Release failed {omega, drift, error, distance, speed}")
        raise NoSolution(f"Momentum check {P, H}")
    if timings:
        med, p95, p99, slowest = map(float, np.percentile(timings, [50, 95, 99, 100]))
    else:
        med = p95 = p99 = slowest = 0.0
    end = Snapshot.last(z)
    if req.closed and np.max(abs(end.q - req.craft.q), initial=0) > 0.001 * D2R:
        raise NoSolution("Failed to restore the requested initial posture")
    state = end.export(req, z["t"][-1])
    if ctrl.budget:
        z["edge_used"] = np.maximum(z["edge_used"], exposure.history())
        state["plume_used"] = dict(zip(("jet_s", "full_s"), z["edge_used"][-1].tolist(), strict=True))
    elif req.plume_used is not None:
        state["plume_used"] = req.plume_used.copy()
    if r.swivel:
        state["nozzle_axes"] = r.swivel.export()
        if r.swivel.deploy:
            state["rear_deploy"] = True
    state["ports"].update({k: 0.0 for k in sorted(off)})
    peak_offset = maxnorm(z["com"][: cut + 1] - req.position)
    metrics, score = performance(
        req, r, end, cut * dt, float(I[-1, 9] / (G0 * ISP)), float(I[-1, 7] * 0.001), peak_offset
    )
    impulse = z["u"][:cut].sum(0) * dt
    limits = np.where(r.caps > 0.0, r.caps, 1.0)
    peak_load = max(
        float((z["u"] / limits).max()), float(z["u"][:, r.aux].sum(1).max()) / max(1.0, r.bank)
    )
    if first_tick and z["u"][: first_tick * stride, r.main].any():
        raise NoSolution("Main nozzle fired during preparation")
    if peak_load > 1.00001 or z["u"][:, ~r.usable].any():
        raise NoSolution("Invalid thrust allocation")
    for t, names in events:
        if np.any(z["u"][round(t / dt) :, [r.names.index(k) for k in names]]):
            raise NoSolution("Disabled valve fired")
    if abs(impulse.sum() - I[-1, 9]) > 1.0e-5:
        raise AssertionError("Impulse accumulator mismatch")
    contact = motor.contact.summary() if motor.contact else None
    if contact:
        for event in contact["episodes"]:
            event["first_point_m"] = (
                np.array(event["first_point_m"]) + req.cruise * event["start_s"]
            ).tolist()
    report = dict(
        passed=True,
        source="simulation" if execution else "forecast",
        self_contact=req.self_contact,
        touch_history=touch_history,
        contact=contact,
        **({"plume_exposure": edge} if edge else {}),
        **({"plume_transfer": motor.transferred.tolist()} if plume_load is not None else {}),
        overlaps=geom["body"],
        overspeed_until_s=motor.overspeed_until,
        bearing_work_J=motor.bearing_work,
        rated_speed_exceeded=bool(motor.rate_peak > 1.00001),
        request=req.export(),
        failures=[{"time_s": t, "valves": names} for t, names in events],
        disabled_at_end=sorted(off),
        initial_momentum=measured_momentum(r, ctrl.start),
        joint_names=[j.name for j in req.craft.table],
        passive_joints=[j.name for j, v in zip(req.craft.table, r.passive, strict=True) if v],
        port_names=r.names,
        **({"gimbal": r.swivel.audit(z)} if r.swivel else {}),
        mass_kg=float(r.mass),
        vehicle=req.craft.name,
        step_s=dt,
        control_s=period,
        ticks=len(timings),
        reserve_retries=ctrl.reserve_retries,
        **({"posture_search": ctrl.stance_report} if ctrl.stance_report is not None else {}),
        main_delay_s=delay,
        main_release_s=first_tick * period,
        cutoff_s=cut * dt,
        coast_s=coast * dt,
        peak_offset_m=peak_offset,
        **metrics,
        score=score,
        jet_frac=peak_load,
        fuel_by_group={
            k: float(impulse[r.groups == k].sum() / (G0 * ISP)) for k in sorted(set(r.groups.tolist()))
        },
        joint_excursion_deg=float(np.max(abs(z["qpos"][:, 7:] - req.craft.q), initial=0) / D2R),
        peak_spin_deg_s=maxnorm(z["qvel"][:, 3:6]) / D2R,
        peak_power_kW=float(motor.power_peak) / 1000,
        torque_frac=float(motor.torque_peak),
        speed_frac=float(motor.rate_peak),
        target_error_deg=error,
        hold_rate_deg_s=omega,
        hold_position_m=distance,
        hold_speed_m_s=speed,
        joint_drift_deg=drift,
        P_error_Ns=P,
        H_error_Nms=H,
        energy_error_J=E,
        median_ms=med,
        p95_ms=p95,
        p99_ms=p99,
        worst_ms=slowest,
        over_period=int(np.count_nonzero(np.asarray(timings) > period * 1000)),
        wall_s=perf_counter() - begin,
        next_state=state,
    )
    if motor.saturate:
        report["saturation"] = dict(
            requested_fraction=motor.request_peak,
            applied_fraction=float(motor.torque_peak),
            active_s=motor.saturated_s,
            max_free_overspeed_growth=motor.unforced_growth,
            max_constrained_overspeed_growth=motor.contact_growth,
            joint_s={
                j.name: float(s) for j, s in zip(req.craft.table, motor.limit_duty, strict=True) if s > 0
            },
        )
    z["integrals"][:, 8] += z["integrals"][:, :3] @ req.cruise
    z["energy"] += r.mass * (z["velocity"] @ req.cruise + 0.5 * req.cruise @ req.cruise)
    z["com"] += z["t"][:, None] * req.cruise
    z["qpos"][:, :3] += z["t"][:, None] * req.cruise
    z["velocity"] += req.cruise
    z["qvel"][:, :3] += req.cruise
    return Rollout(z, report, timings, req.craft.plant.xml)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("request", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=45.0)
    parser.add_argument("--resolution", type=int, default=1)
    parser.add_argument(
        "--refine", action="store_true", help="Predict the same cutoff on a half-step grid"
    )
    parser.add_argument("--disable", type=Path, help='JSON such as {"1.60":["rcs_cap_l"]}')
    args = parser.parse_args()
    job = None
    try:
        job = json.loads(args.request.read_text())
        events = json.loads(args.disable.read_text()) if args.disable else {}
        if not isinstance(events, dict):
            raise ValueError("Expected an object mapping times to failed valves")
        result = rollout(job, timeout=args.timeout, resolution=args.resolution, disable=events)
    except (ValueError, ArithmeticError, ControlError) as exc:
        path = record_rejection(args.output, exc, job)
        parser.error(f"{exc} (see {path})")
    result.save(args.output)
    if args.refine:
        try:
            fine = predict(
                job,
                timeout=args.timeout,
                resolution=2 * args.resolution,
                disable=events,
                cut_at=result.report["cutoff_s"],
            )
        except (ValueError, ArithmeticError) as exc:
            path = record_rejection(args.output, exc, job)
            parser.error(f"Refinement failed: {exc} (see {path})")
        write(args.output / "refined.json", fine.report)
    print(
        json.dumps(
            {
                k: v
                for k, v in result.report.items()
                if k == "weftlark" or isinstance(v, (str, bool, int, float))
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
