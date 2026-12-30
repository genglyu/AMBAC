"""Run a retained program without the hidden mass or inertia in the servo.

Only the physical engine and post-flight scorer use the perturbed plant. Every
motor effort is computed on a private second model driven by observed rotation,
angular velocity and actuator encoders. A numerical rehearsal is a fresh run.
"""

from dataclasses import replace

import mujoco as mj
import numpy as np

from ....simulate import _CALLBACK_LOCK
from ...common import G0, HOLD
from ...flight import PERIOD, Motor
from ...ms_aperture import fired, replay
from ...ms_comparison import ASSETS, scenario
from ...ms_trim_mesh import mesh
from ..coupled.command import Reference
from ..economy.plant import HORIZON
from ..economy.shoot import validate
from ..evidence import assess
from ..packet import Motion


class Observer:
    """No absolute position, mass, total momentum, contact or measured wrench."""

    def __init__(self, assembly, dt):
        self.model = assembly.rig.m
        self.d = mj.MjData(self.model)
        self.motor = Motor(assembly.rig, None, dt)

    def read(self, angles, rates):
        d = self.d
        d.qpos[3:] = angles
        d.qvel[3:] = rates
        mj.mj_fwdPosition(self.model, d)
        mj.mj_fwdVelocity(self.model, d)
        return d

    def output(self, angles, rates):
        d = self.read(angles, rates)
        self.motor(self.model, d)
        return d.ctrl


class Dynamics:
    def __init__(self, actual, inner):
        self.plant = actual.rig
        self.servo = inner
        self.moments = np.zeros(3)

    def __call__(self, m, d):
        servo = self.servo
        index = servo.motor.sub
        tau = servo.output(d.qpos[3:], d.qvel[3:])
        d.ctrl[:] = tau
        points, forces = self.plant.fire(d, servo.motor.levels)
        # Integrate the actual external moment for post-flight verification.
        self.moments += servo.motor.weights[index] * np.cross(points - d.subtree_com[1], forces).sum(0)
        if m.npair and d.nefc:
            raise ArithmeticError("Body contact")


def fly(plant, belief, program, locked, res, *, session=None, feedback=None):
    """Run 450 intervals, disable all actions and observe two more seconds."""
    if res not in (12, 24) or plant.rig.m is belief.rig.m:
        raise ValueError("Need independent models and an approved clock")
    validate(belief, program, locked)
    r = plant.rig
    m = r.m
    d = mj.MjData(m)
    dt = 0.01 / res
    m.opt.timestep = dt
    cut = round(HORIZON / dt)
    count = cut + round(HOLD / dt) + 1
    stride = round(PERIOD / dt)
    t = np.arange(count) * dt
    path = Reference(program, belief.check, belief.request.target)
    ref = path.sample(np.arange(2 * count - 1) * (0.5 * dt), HORIZON)
    d.qpos[:] = plant.check.x.pos
    inner = Observer(belief, dt)
    motor = inner.motor
    world = Dynamics(plant, inner)
    zero = np.zeros(r.ng)
    z = dict(t=t)
    for key, size in [
        ("qpos", m.nq),
        ("qvel", m.nv),
        ("u", r.ng),
        ("tau", m.nu),
        ("com", 3),
        ("velocity", 3),
        ("H", 3),
        ("integrals", 10),
    ]:
        z[key] = np.zeros((count, size))
    with _CALLBACK_LOCK:
        previous = mj.get_mjcb_control()
        try:
            mj.set_mjcb_control(world)
            for i in range(count):
                if i == cut:
                    mj.set_mjcb_control(None)
                    d.ctrl.fill(0)
                    d.qfrc_applied.fill(0)
                    motor.levels = zero
                mj.mj_fwdPosition(m, d)
                if m.npair and d.nefc:
                    raise ArithmeticError("Unexpected contact on the grid")
                mj.mj_fwdVelocity(m, d)
                mj.mj_subtreeVel(m, d)
                if i <= cut and not i % stride:
                    if session:
                        session.boundary(d.time)
                        if i == cut:
                            session.finish()
                    if i < cut:
                        j = i // stride
                        if session:
                            session.sense(d.qpos[3:], d.qvel[3:])
                        if feedback:
                            feedback.update(j, d.qpos[3:], d.qvel[3:])
                        motion = Motion.tracking(belief.rig, path.series[j], ref, i, stride)
                        if feedback:
                            motion = feedback.apply(j, motion)
                        if session:
                            motion = session.dispatch(belief.rig, motion)
                        motor.joint_start = 2 * i
                        motor.joint_target = motion
                        motor.levels = motion.levels
                z["qpos"][i] = d.qpos
                z["qvel"][i] = d.qvel
                z["u"][i] = motor.levels
                z["com"][i] = d.subtree_com[1]
                z["velocity"][i] = d.subtree_linvel[1]
                z["H"][i] = d.subtree_angmom[1]
                z["integrals"][i] = motor.total
                z["integrals"][i, 3:6] = world.moments
                if i + 1 < count:
                    motor.step = i
                    motor.sub = 0
                    mj.mj_step(m, d)
                    if i < cut:
                        if motor.sub != 4:
                            raise ArithmeticError("Unexpected integration scheme")
                        z["tau"][i] = motor.tau
            if np.any(d.warning.number) or abs(d.time - t[-1]) > 1e-7:
                raise ArithmeticError("Unexpected simulator clock or warning")
        finally:
            mj.set_mjcb_control(previous)
    if (
        not np.allclose(z["com"][0], 0, atol=1e-10)
        or z["qvel"][0].any()
        or z["tau"][cut:].any()
        or z["u"][cut:].any()
    ):
        raise ArithmeticError("Unexpected initial or exit state")
    if not np.array_equal(z["u"][:cut], np.repeat(path.series, stride, axis=0)):
        raise ArithmeticError("Incorrect jet command")
    row = dict(
        step_s=dt,
        time_s=HORIZON,
        drift_s=HOLD,
        torque_frac=float(motor.effort_frac),
        peak_power_kW=motor.peak_watts / 1000,
        work_kJ=float(motor.total[7] / 1000),
        speed_frac=float(motor.peak_rate),
        scalar_Ns=float(motor.total[9]),
        range_excess=float(motor.range_excess),
        wheel_torque_use=float(max(motor.motor_peaks[-3:] / r.effort[-3:])),
    )
    return row, z


def score(plant, row, z, *, locked=False, geometry=True):
    """Read post-flight data including the entire unpowered coast."""
    req = replace(plant.request, mode="auto")
    f = assess(z, req.export(), row, plant.rig)
    coast = z["t"] >= HORIZON - 1e-8
    q = z["qpos"][:, 7:-3]
    rates = z["qvel"][:, 6:]
    delta = float(np.rad2deg(abs(q[coast] - q[0]).max()))
    stop = float(np.rad2deg(abs(rates[coast]).max()))
    sweep = float(np.rad2deg(np.ptp(q, axis=0).max()))
    used = float(np.max(abs(rates[:, -3:]) / plant.rig.speed[-3:]))
    lo, hi = plant.rig.range
    allq = z["qpos"][:, 7:]
    margin = float(np.min(np.minimum(hi - allq, allq - lo) / (hi - lo)))
    path = float(np.linalg.norm(z["com"] - z["com"][0], axis=1).max())
    f.require("target", "joint_return", delta <= 0.001)
    f.require("constraints", "rest", stop <= 0.001)
    if locked:
        f.require("history", "held_posture", sweep <= 0.001)
    f.require("history", "supply", f.metrics["jet_frac"] <= 0.990001)
    f.require("history", "impulse", abs(row["scalar_Ns"] - row["step_s"] * z["u"].sum()) < 1e-5)
    f.require("history", "range", row["range_excess"] <= 1e-7 and margin >= 0.01 - 1e-6)
    f.require("history", "peak_speed", row["speed_frac"] <= 1.000001)
    f.require("history", "jet_budget", z["u"].sum(1).max() <= scenario(plant.name)[2] * G0 + 1e-3)
    f.require("history", "peak_torque", row["torque_frac"] <= 1.000001)
    f.require("history", "force_couple", path <= 1e-4)
    if geometry:
        f.require("history", "envelope", req.craft.audit(q, fired(z["u"]))["passed"])
        if z["u"].any():
            plume = replay(
                req.craft.plant, mesh(ASSETS, plant.name), z | dict(qpos=z["qpos"][:, :-3]), []
            )
            f.require("history", "plume", plume["measured_clear"] and plume["supplement_clear"])
    else:
        f.require("history", "envelope", None)
    f.metrics.update(
        row,
        return_deg=delta,
        rest_deg_s=stop,
        sweep_deg=sweep,
        wheel_use=used,
        path_error_m=path,
        reserve=margin,
    )
    return f
