"""Fuel depletion on a complete articulated departure.

One of three existing hull volumes contains 4.5 t of usable propellant.
All three versions start with the very same mass, COM and inertia.
Lost material leaves with the local translation and spin of its tank.
The nozzle already supplies the relative exhaust impulse. We omit slosh,
line inertia and in-transit mass. Neither mass changes nor the controller
can overwrite the moving base. All flux audits use one inertial origin.
"""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import brentq, root
from scipy.spatial.transform import Rotation

from ..simulate import _CALLBACK_LOCK
from .common import D2R, G0, ISP, unit
from .effort import Vehicle
from .flight import Motor, norm
from .mechanical import GROSS, boxes
from .retreat import CORRIDOR, DT, LEAN, PUSH, RESERVE, Exit, horizon, ray
from .slew import step

VE = G0 * ISP
TANKS = {"waist": 0, "chest": 1, "pack": 3}
CAPACITY = 4500.0
FLOW = 560000.0 / VE


def parallel(p):
    return (p @ p) * np.eye(3) - np.outer(p, p)


def rotation(q):
    return Rotation.from_quat(q, scalar_first=True)


@dataclass(frozen=True)
class Tank:
    position: np.ndarray
    inertia: np.ndarray

    @classmethod
    def from_hull(cls, name):
        b = boxes()["hull"][TANKS[name]]
        assert b["mass"] > CAPACITY
        d = np.array(b["size"])
        return cls(np.array(b["center"], float), np.diag((d @ d - d * d) / 12.0))

    def local(self, d):
        R = rotation(d.qpos[3:7])
        w = d.qvel[3:6]
        return (d.qpos[:3] + R.apply(self.position), d.qvel[:3] + R.apply(np.cross(w, self.position)))

    def flux(self, d):
        r, v = self.local(d)
        w = d.qvel[3:6]
        h = self.inertia @ w
        return np.r_[v, np.cross(r, v) + rotation(d.qpos[3:7]).apply(h), 0.5 * (v @ v + w @ h)]


class ChangingMass:
    """Recompute hull inertia about its actual COM. The other links are unchanged."""

    def __init__(self, rig, tank, loss=None):
        self.tank = tank
        self.rig = rig
        m = rig.m
        self.temp = mj.MjData(m)
        self.base = Vehicle("rx78")
        self.initial = m.body_mass[1]
        self.center = m.body_ipos[1].copy()
        A = rotation(m.body_iquat[1]).as_matrix()
        self.tensor = (A * m.body_inertia[1]) @ A.T + self.initial * parallel(self.center)
        self.specific = tank.inertia + parallel(tank.position)
        self.used = 0.0
        self.carried = np.zeros(7)
        self.loss = loss
        if abs(rig.mass - GROSS) > 1.0e-6:
            raise ValueError("Use a fresh full vehicle")

    def drain(self, used, d=None):
        if not np.isfinite(used) or used < self.used - 1.0e-7 or used > CAPACITY:
            raise ValueError("Invalid remaining propellant")
        change = used - self.used
        if change < 1.0e-10:
            return
        if d is not None:
            self.carried += change * self.tank.flux(d)
        kg = self.initial - used
        center = (self.initial * self.center - used * self.tank.position) / kg
        eig, Q = np.linalg.eigh(self.tensor - used * self.specific - kg * parallel(center))
        if eig.min() <= 0.0 or eig.max() > eig.sum() * 0.5:
            raise ArithmeticError("Nonphysical inertia")
        if np.linalg.det(Q) < 0.0:
            Q[:, 0] *= -1.0
        m = self.rig.m
        m.body_mass[1] = kg
        m.body_ipos[1] = center
        m.body_inertia[1] = eig
        m.body_iquat[1] = Rotation.from_matrix(Q).as_quat(scalar_first=True)
        mj.mj_setConst(m, self.temp)
        self.rig.mass = float(m.body_subtreemass[1])
        if abs(self.rig.mass - GROSS + used) > 1.0e-6:
            raise ArithmeticError("Stale mass cache")
        self.used = used

    def virtual(self, d):
        """Smooth centre of the initial material, evaluated at the current pose."""
        x, v = self.tank.local(d)
        k = self.used / GROSS
        return (d.subtree_com[1] * (1.0 - k) + x * k, d.subtree_linvel[1] * (1.0 - k) + v * k)

    def bias(self, q, dq, ddq, w, alpha):
        """Acceleration of the virtual centre minus F/m, in the body frame.

        At the instantaneous configuration, let gamma be the tank acceleration
        relative to the initial-mass centre. Then m*a_virtual - used*gamma = F.
        There is no derivative of a moving mass fraction in this formula.
        """
        b = self.base
        b.at(q, dq, ddq, w, alpha)
        a = -(b.d.qfrc_bias[:3] + b.M[:3, 3:6] @ alpha + b.M[:3, 6:] @ ddq) / GROSS
        r = self.tank.position
        gamma = a + np.cross(alpha, r) + np.cross(w, np.cross(w, r))
        return gamma * self.used / self.rig.mass

    def advance(self, i, *state):
        self.drain(0.5 * (self.loss[i] + self.loss[i + 1]))
        return self.bias(*state)


class Balance:
    """Arm swing moves the line through the COM, nozzle steering trims small changes."""

    def __init__(self, tank):
        self.tank = tank
        r = self.rig = Vehicle("rx78")
        self.mount = Exit(30.0, 15.0, 12.0, 46.0, direction=-1.0)
        r.steering = self.mount
        r.steering_axes = self.mount.target
        x = r.at(PUSH)
        self.ids = ids = self.mount.ids
        self.axis = ray(LEAN)
        self.side = np.cross([0.0, 1.0, 0.0], self.axis)
        self.loc = x.r[ids].copy()
        self.n = x.n[ids].copy()
        self.basis = r.d.xmat[r.bodies[ids]].reshape(-1, 3, 3).copy()
        self.force = r.caps[ids, None] * 0.001

    def center(self, shoulder, loss):
        q = PUSH.copy()
        q[[0, 4]] = shoulder
        return (GROSS * self.rig.at(q).c - self.tank.position * loss) / (GROSS - loss)

    def arm(self, loss):
        def moment(theta):
            c = self.center(theta, loss)
            return np.cross(self.loc - c, self.n * self.force).sum(0)[1]

        return brentq(moment, -75.0 * D2R, 0.0)

    def align(self, shoulder, loss):
        """Symmetric pitch corrections to the body-frame pack and foot axes."""
        c = self.center(shoulder, loss)

        def equations(z, full=False):
            turns = np.repeat(z, [2, 8])
            n = Rotation.from_euler("y", turns[:, None]).apply(self.n)
            F = self.force * n
            moment = np.cross(self.loc - c, F).sum(0)
            if full:
                return (self.basis.transpose(0, 2, 1) @ n[..., None])[..., 0], F.sum(0), moment
            return np.array([F.sum(0) @ self.side, moment[1]])

        sol = root(equations, np.array([0.0, 0.0]))
        if norm(equations(sol.x)) > 1.0e-7:
            raise ValueError("Could not trim")
        return equations(sol.x, True)


class BalancedExit(Exit):
    """Prepare both arms during the turn. Keep the final two seconds fully throttled."""

    def __init__(self, balance, loss, *, arms=True):
        super().__init__(30.0, 15.0, 12.0, 46.0, direction=-1.0)
        loss = np.asarray(loss, float)
        if (
            loss.shape != (self.num + 1,)
            or not np.isfinite(loss).all()
            or abs(loss[0]) > 1.0e-6
            or np.min(np.diff(loss)) < -1.0e-7
            or loss[-1] > CAPACITY
        ):
            raise ValueError("Expected a monotone depletion profile within capacity")
        self.loss = loss
        # A small extra arm swing reserves cone travel. The table below
        # recomputes the nozzle offsets for the predicted mass, without
        # subtracting the extra 120 kg from the actual vehicle.
        self.shoulder = balance.arm(min(CAPACITY, loss[-1] + 120.0)) if arms else PUSH[0]
        self.targets[-2:, [3, 7]] = self.shoulder
        # Blend a small trim change into the turn, then follow the moving
        # mass centre with the two pitch angles throughout the final burn.
        start = round(self.times[-2] / DT)
        if loss[-1] <= loss[start]:
            raise ValueError("Full-throttle phase must consume fuel")
        points = np.linspace(loss[start], loss[-1], 9)
        data = [balance.align(self.shoulder, l) for l in points]
        self.axes = CubicSpline(points, np.array([z[0] for z in data]))
        self.plateau = points[0]
        self.schedule = np.arange(self.num + 1) * DT
        F = CubicSpline(points, np.array([z[1] @ balance.axis for z in data]))
        mid = 0.5 * (loss[start:-1] + loss[start + 1 :])
        self.full_acceleration = F(mid) * 1000.0 / (GROSS - mid)
        g = self.directions(self.schedule)
        angle = 2.0 * np.arcsin(norm(g - self.nominal) * 0.5) / D2R
        if angle[:, :2].max() > 15.00001 or angle[:, 2:].max() > 10.00001:
            raise ValueError("Outside gimbal cone")

    def directions(self, t):
        t = np.atleast_1d(t)
        nominal = super().directions(t)
        H = step(np.clip((t - self.times[2]) / self.stages[2].seconds, 0.0, 1.0))[0]
        val = np.maximum(self.plateau, np.interp(t, self.schedule, self.loss))
        return unit(nominal + H[:, None, None] * (self.axes(val) - self.target))


def plan_exit(tank, loss, reserve=RESERVE):
    balance = Balance(tank)
    plan = BalancedExit(balance, loss)
    rig = Vehicle("rx78")
    horizon(
        plan,
        rig,
        reserve=reserve,
        no_advance=True,
        limit=CORRIDOR,
        gate=(2, 30.0),
        mass_model=ChangingMass(rig, tank, loss),
    )
    return plan


def allocate(plant, now, mid, d, minimum=None):
    """Feedback on the smooth material reference point. No COM resets."""
    rig = plant.rig
    position, velocity = plant.virtual(d)
    R = rotation(d.qpos[3:7])
    dr = R.inv() * now.R
    alpha = mid.alpha + 10.0 * (dr.apply(now.w) - d.qvel[3:6]) + 25.0 * dr.as_rotvec()
    A = R * now.R.inv() * mid.R
    a0 = mid.a + 16.0 * (now.p - position) + 8.0 * (now.v - velocity)
    args = mid.q, mid.dq, mid.ddq, mid.w, alpha
    desired = A.inv().apply(a0) - plant.bias(*args)
    return rig.allocate(rig.at(*args, desired), minimum=minimum)[0]


def rollout(tank, plan, *, resolution=1, replay=None):
    """Fly once from rest. Integrate to the half-mass point on every RK4 interval.

    With replay set, hold the old valve histories, keeping only the internal
    joint servos active. The other mode reallocates at 25 Hz. Both use actual
    delivered impulses to update the inertial parameters and flux accounts.
    """
    if not isinstance(resolution, int) or resolution < 1:
        raise ValueError("Resolution must be a positive integer")
    rig = Vehicle("rx78")
    if replay is not None and np.shape(replay) != (plan.num, rig.ng):
        raise ValueError("Expected a full command history at the control rate")
    plant = ChangingMass(rig, tank)
    rig.steering = plan
    m = rig.m
    dt = 0.01 / resolution
    m.opt.timestep = dt
    stride = round(DT / dt)
    end = round(plan.T / dt)
    t = np.arange(end + round(2.0 / dt) + 1) * dt
    half = np.arange(2 * len(t) - 1) * dt * 0.5
    ref = plan.sample(half, plan.T)
    d = mj.MjData(m)
    d.qpos[3:7] = ref.R[0].as_quat(scalar_first=True)
    d.qpos[7:] = ref.q[0]
    mj.mj_fwdPosition(m, d)
    d.qpos[:3] -= d.subtree_com[1]
    motor = Motor(rig, ref, dt)
    motor.steering = plan.directions(half)
    motor.moment_origin = np.zeros(3)
    fields = dict(
        qpos=m.nq,
        qvel=m.nv,
        com=3,
        velocity=3,
        H=3,
        force=3,
        moment=3,
        virtual=3,
        virtual_velocity=3,
        u=rig.ng,
        tau=m.nu,
        integrals=10,
        flux=7,
        balance=7,
    )
    z = {k: np.zeros((len(t), v)) for k, v in fields.items()}
    z.update(t=t, gimbal=motor.steering[::2], energy=np.zeros(len(t)), mass=np.zeros(len(t)))
    with _CALLBACK_LOCK:
        previous = mj.get_mjcb_control()
        try:
            mj.set_mjcb_control(None)
            for i, clock in enumerate(t):
                mj.mj_fwdPosition(m, d)
                mj.mj_fwdVelocity(m, d)
                mj.mj_subtreeVel(m, d)
                if i == end:
                    d.ctrl.fill(0)
                    d.qfrc_applied.fill(0)
                    d.xfrc_applied.fill(0)
                    motor.levels.fill(0)
                if i < end and not i % stride:
                    j = i // stride
                    if replay is None:
                        rig.steering_axes = motor.steering[2 * i + stride]
                        try:
                            motor.levels = allocate(
                                plant, ref[2 * i], ref[2 * i + stride], d, plan.minimum.get(j)
                            )
                        except ValueError as exc:
                            raise ValueError(
                                f"Valve allocation at t={clock:.3f}, fuel {plant.used:.1f} kg"
                            ) from exc
                    else:
                        motor.levels = replay[j].copy()
                z["qpos"][i] = d.qpos
                z["qvel"][i] = d.qvel
                z["com"][i] = c = d.subtree_com[1].copy()
                z["velocity"][i] = v = d.subtree_linvel[1].copy()
                z["H"][i] = d.subtree_angmom[1]
                z["virtual"][i], z["virtual_velocity"][i] = plant.virtual(d)
                z["mass"][i] = rig.mass
                z["u"][i] = motor.levels
                z["integrals"][i] = motor.total
                rig.steering_axes = motor.steering[2 * i]
                F = rig.axes(d) * motor.levels[:, None]
                z["force"][i] = F.sum(0)
                z["moment"][i] = np.cross(d.site_xpos[rig.ids] - c, F).sum(0)
                mj.mj_fullM(m, d, motor.mass)
                z["energy"][i] = energy = 0.5 * d.qvel @ motor.mass @ d.qvel
                net = np.r_[rig.mass * v, z["H"][i] + np.cross(c, rig.mass * v), energy]
                z["flux"][i] = plant.carried
                z["balance"][i] = (
                    net + plant.carried - np.r_[motor.total[:6], motor.total[6] + motor.total[8]]
                )
                if i >= end:
                    if i + 1 < len(t):
                        mj.mj_step(m, d)
                    continue
                used = plant.used
                dm = float(dt * motor.levels.sum() / VE)
                plant.drain(used + 0.5 * dm, d)
                motor.step = i
                motor.sub = 0
                mj.set_mjcb_control(motor)
                mj.mj_step(m, d)
                mj.set_mjcb_control(None)
                if motor.sub != 4:
                    raise ArithmeticError("Expected RK4")
                z["tau"][i] = motor.tau
                plant.drain(used + dm, d)
            if np.any(d.warning.number) or abs(d.time - t[-1]) > 1.0e-7:
                raise ArithmeticError("Depletion integration")
        finally:
            mj.set_mjcb_control(previous)
    z.update(
        q_cmd=ref.q[::2], p_cmd=ref.p[::2], v_cmd=ref.v[::2], r_cmd=ref.R[::2].as_quat(scalar_first=True)
    )
    return z, dict(
        torque_ratio=motor.effort_frac,
        rate_ratio=motor.peak_rate,
        range_excess=motor.range_excess,
        peak_power_kW=motor.peak_watts * 0.001,
    )
