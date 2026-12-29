"""Flight controller for the articulated models. All verification uses mj_step."""

from dataclasses import replace

import mujoco as mj
import numpy as np

from .dynamics import MAX_THRUST, Controller, motor_effort
from .simulate import simulate
from .spatial import (
    Connection,
    cross_inertia,
    model,
    path,
    pod_names,
    profile,
    rotation,
    set_motor_limits,
)


class PodCluster:
    """Four ideal vector pods. Each selects the closest of six gimballed axes."""

    def __init__(self, m, plan):
        self.sites = [m.site(tag).id for tag in pod_names(m)]
        self.limit = MAX_THRUST
        self.bodies = [int(m.site_bodyid[i]) for i in self.sites]
        self.base = m.body("trunk").id
        self.forces = np.zeros((len(self.sites), 3))
        self.zero = np.zeros(3)
        self.moment = np.asarray(plan.moment)
        self.off = plan.mount == "off"
        self.resultant = None  # optional world force through the instantaneous COM
        self.h0 = None
        if any(plan.spin):
            c = Connection(m)
            inertia = (
                c.matrices(np.asarray(plan.q0)[None])[0, :, :3] if hasattr(plan, "q0") else c.initial
            )
            self.h0 = inertia @ np.deg2rad(plan.spin)
        self.peak_force = self.gimbal = self.peak_gimbal = 0.0
        self.fixed_axes = False
        self.fixed_peak = self.scalar_thrust = 0.0

    def apply(self, m, d, command):
        d.qfrc_applied.fill(0)
        if self.off:
            return
        f, slope, brake, brake_slope = command
        w = d.qvel[3:6]
        torque = slope * self.moment + f * np.cross(w, self.moment)
        if self.h0 is not None:
            torque += brake_slope * self.h0 + brake * np.cross(w, self.h0)
        rotation_matrix = d.xmat[self.base].reshape(3, 3)
        points = d.site_xpos[self.sites]
        couple = rotation_matrix @ torque
        if self.resultant is None:
            self.forces = cross_inertia(points, couple)
        else:
            # Add an arbitrary resultant and cancel its moment about the
            # instantaneous COM using the same four physical attachment sites.
            offset = points.mean(axis=0) - d.subtree_com[self.base]
            couple -= np.cross(offset, self.resultant)
            self.forces = cross_inertia(points, couple) + self.resultant / len(points)
        axes = d.site_xmat[self.sites].reshape(-1, 3, 3)
        local = np.einsum("nij,ni->nj", axes, self.forces)
        summed = np.abs(local).sum(axis=1)
        self.fixed_peak = max(self.fixed_peak, summed.max())
        if self.fixed_axes:
            # Six co-located fixed nozzles per pod. The three signed commands
            # select +X/-X, +Y/-Y and +Z/-Z, and share the 1 kN supply.
            self.peak_force = max(self.peak_force, summed.max())
            local *= np.minimum(1.0, self.limit / np.maximum(summed, 1.0e-15))[:, None]
            self.scalar_thrust = np.abs(local).sum()
            components = axes.transpose(0, 2, 1) * local[:, :, None]
            self.forces = components.sum(axis=1)
            for r, b, commands in zip(points, self.bodies, components, strict=True):
                for force in commands:
                    mj.mj_applyFT(m, d, force, self.zero, r, b, d.qfrc_applied)
            return
        sizes = np.linalg.norm(self.forces, axis=1)
        self.peak_force = max(self.peak_force, sizes.max())
        # Track the demanded force. Any clipping also invalidates the run.
        self.forces *= np.minimum(1.0, self.limit / np.maximum(sizes, 1.0e-15))[:, None]
        self.scalar_thrust = np.linalg.norm(self.forces, axis=1).sum()
        cos = np.max(np.abs(local), axis=1) / np.maximum(sizes, 1.0e-15)
        self.gimbal = np.arccos(np.clip(np.where(sizes > 1.0e-10, cos, 1.0).min(), 0.0, 1.0))
        self.peak_gimbal = max(self.peak_gimbal, self.gimbal)
        for r, b, force in zip(points, self.bodies, self.forces, strict=True):
            mj.mj_applyFT(m, d, force, self.zero, r, b, d.qfrc_applied)


class FlightController(Controller):
    def __init__(self, m, plan, steps):
        self.steps = steps
        self.period = plan.duration / plan.cycles
        self.frequency = 32.0 / self.period
        n, rem = divmod(steps, plan.cycles)
        if rem or not np.isclose(plan.duty * n, round(plan.duty * n), atol=1.0e-9, rtol=0):
            raise ValueError("Align RCS switching times with engine steps")
        single = plan.trajectory(2 * n) if hasattr(plan, "trajectory") else path(plan.keys, 2 * n)
        self.path = np.concatenate(
            [np.tile(single[:, :-1], (1, plan.cycles, 1)), single[:, -1:]], axis=1
        )
        self.path[1] /= self.period
        self.path[2] /= self.period**2
        # A valve transition is discontinuous. All RK4 evaluations within
        # one step must use the same pulse sign, including the last endpoint.
        f, slope = profile(np.linspace(0.0, 1.0, 2 * n + 1), plan.duty, (np.arange(n) + 0.5) / n)
        self.envelope = np.r_[np.tile(f[:-1], plan.cycles), 0.0] / self.period
        self.slope = np.r_[np.tile(slope, plan.cycles), 0.0] / self.period**2
        self.brake = np.linspace(1.0, 0.0, 2 * steps + 1)
        self.jets = PodCluster(m, plan)
        self.estimate = None
        self.setup(m)

    def nominal_servo(self, nominal, bandwidth):
        """Use only nominal inertia and measured q, qdot for motor feedback."""
        self.estimate = (nominal, mj.MjData(nominal), np.empty_like(self.mass))
        self.frequency = bandwidth / self.period

    def extend_servo(self, count):
        """Keep the motor controller on at the final pose before power-off."""
        self.path = np.pad(self.path, ((0, 0), (0, 2 * count), (0, 0)), mode="edge")
        self.slope = np.pad(self.slope, (0, count))
        self.envelope = np.pad(self.envelope, (0, 2 * count))
        self.brake = np.pad(self.brake, (0, 2 * count))
        self.cutoff = self.steps
        self.steps += count

    def joint_effort(self, m, d, acc):
        if self.estimate is None:
            return super().joint_effort(m, d, acc)
        nominal, observer, mass = self.estimate
        observer.qpos[:] = d.qpos
        observer.qvel[:] = d.qvel
        # Point forces depend on measured link poses, not the inertias.
        observer.qfrc_applied[:] = d.qfrc_applied
        mj.mj_fwdPosition(nominal, observer)
        mj.mj_fwdVelocity(nominal, observer)
        command = motor_effort(nominal, observer, acc, mass)
        # Store the true matrix only for metering kinetic energy.
        mj.mj_fullM(m, d, self.mass)
        return command

    def apply_jets(self, m, d, i):
        slope = -1.0 / self.period if self.step < getattr(self, "cutoff", self.steps) else 0.0
        self.jets.apply(m, d, (self.envelope[i], self.slope[self.step], self.brake[i], slope))
        if self.jets.off:
            return 0.0
        return self.jets.scalar_thrust


def fly(
    plan,
    cap=1.0e5,
    rate=90.0,
    steps=1600,
    dwell=2.0,
    *,
    check=True,
    jets_disabled=False,
    fixed_axes=False,
    plant=None,
    state=None,
    nominal_servo=None,
    bandwidth=128.0,
    settling_steps=0,
    controller=None,
    pod_limit=MAX_THRUST,
    execution=None,
):
    """Simulate, then cut all commands and observe free drift during a hold."""
    dt = plan.duration / (plan.cycles * steps)
    m = model(dt, cap) if plant is None else plant
    if plant is not None:
        m.opt.timestep = dt
        set_motor_limits(m, cap)
    if execution is not None:
        if controller is not None or nominal_servo is not None or settling_steps or jets_disabled:
            raise ValueError("Incompatible articulated flight profile")
        controller = execution.controller(m, plan, steps * plan.cycles)
    flight = FlightController(m, plan, steps * plan.cycles) if controller is None else controller
    if flight.steps != steps * plan.cycles:
        raise ValueError("Controller and integration horizon do not match")
    if nominal_servo is not None:
        flight.nominal_servo(nominal_servo, bandwidth)
    if settling_steps:
        flight.extend_servo(settling_steps)
        plan = replace(plan, duration=plan.duration + settling_steps * dt)
    flight.jets.fixed_axes = fixed_axes
    flight.jets.limit = pod_limit
    if jets_disabled:
        flight.jets.off = True
    result = simulate(m, plan, np.deg2rad(rate), controller=flight, state=state, execution=execution)
    s, a = result.stats, result.data
    if settling_steps:
        s["settling_s"] = settling_steps * dt
    target = rotation(plan.goal)
    attitudes = rotation(a["qpos"][:, 3:7])
    a["error_deg"] = np.rad2deg((target.inv() * attitudes).magnitude())
    a["speed_deg_s"] = np.rad2deg(np.linalg.norm(a["qvel"][:, 3:6], axis=1))
    a["omega_deg_s"] = np.rad2deg(a["qvel"][:, 3:6])
    a["rotvec_deg"] = (rotation(plan.start).inv() * attitudes).as_rotvec(degrees=True)
    a["joint_deg"] = np.rad2deg(a["qpos"][:, 7:])
    a["overlap"] = (np.abs(a["omega_deg_s"]) > 0.05).sum(axis=1)
    s.update(
        target_angle_deg=a["error_deg"][0],
        attitude_error_deg=a["error_deg"][-1],
        peak_gimbal_deg=np.rad2deg(flight.jets.peak_gimbal),
        peak_jet_N=flight.jets.peak_force,
        fixed_axes_demand_N=flight.jets.fixed_peak,
        fixed_axes=fixed_axes,
        elbow_l_deg=a["joint_deg"][:, m.actuator("elbow_l").id].max(),
        elbow_r_deg=a["joint_deg"][:, m.actuator("elbow_r").id].max(),
        knee_l_deg=a["joint_deg"][:, m.actuator("knee_l").id].max(),
        knee_r_deg=a["joint_deg"][:, m.actuator("knee_r").id].max(),
        simultaneous_xyz_fraction=(a["overlap"][1:] == 3).mean(),
        integrated_rotation_deg=np.trapezoid(a["speed_deg_s"], a["t"]),
        initial_H_Nms=np.linalg.norm(a["H"][0]),
        final_H_Nms=np.linalg.norm(a["H"][-1]),
    )
    # Independent free run with zero commands, starting at the actual final
    # state. No joint servo, attitude clamp or velocity reset during the hold.
    if state is None:
        d = mj.MjData(m)
        d.qpos[:] = a["qpos"][-1]
        d.qvel[:] = a["qvel"][-1]
    else:
        # Waypoint mode integrates the same live state through every coast.
        d = state
        d.ctrl.fill(0.0)
        d.qfrc_applied.fill(0.0)
    t0 = d.time
    if dwell <= 0:
        raise ValueError("Dwell must be positive")
    ticks = max(1, int(np.ceil(dwell / 0.04)))
    m.opt.timestep = dwell / (ticks * 20)
    history = [np.r_[d.time - t0, d.qpos, d.qvel]]
    for _ in range(20):
        if execution is not None:
            execution.check_unpowered(d)
        mj.mj_step(m, d, nstep=ticks)
        history.append(np.r_[d.time - t0, d.qpos, d.qvel])
    if execution is not None:
        execution.check_unpowered(d)
    hold = a["hold"] = np.asarray(history)
    error = np.rad2deg((target.inv() * rotation(hold[:, 4:8])).magnitude())
    omega = np.rad2deg(np.linalg.norm(hold[:, m.nq + 4 : m.nq + 7], axis=1))
    s.update(
        hold_s=dwell,
        hold_error_deg=error.max(),
        hold_omega_deg_s=omega.max(),
        hold_joint_drift_deg=np.rad2deg(np.abs(hold[:, 8 : m.nq + 1] - hold[:1, 8 : m.nq + 1]).max()),
    )
    if check:
        result.validate(closed=plan.closed)
        bounds = dict(
            attitude_error_deg=0.001,
            hold_error_deg=0.001,
            hold_omega_deg_s=0.001,
            hold_joint_drift_deg=0.001,
            peak_jet_N=pod_limit + 1.0e-6,
        )
        bad = {k: (s[k], v) for k, v in bounds.items() if not 0 <= s[k] <= v}
        if bad:
            raise AssertionError(f"Failed SO(3) checks {bad}")
    return result
