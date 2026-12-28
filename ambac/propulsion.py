"""Unilateral backpack and calf propulsion, isolated from the four RCS pods.

The split 2 x 24,000 + 2 x 3,750 kgf is an RX-78-2 sensitivity case. The
entire secondary budget is assigned to the two calf sites for this experiment.
There are no simultaneous sole thrusters, no opposite valves and no base torque.
"""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.optimize import linprog, minimize

from .constrained import Separation
from .continuation import READY, Segment, arc_for
from .dynamics import G0, Controller, motor_effort
from .origin import SITES, Layout, dexterous
from .release import ramp, run_phase
from .simulate import simulate
from .spatial import IDENTITY, ZERO, Connection, integrate, rotation

BUDGET = G0 * np.array([24000.0, 24000.0, 3750.0, 3750.0])
THROTTLE = 1.0e5
DURATION = 0.60
REFERENCE = Layout()


class Engines:
    def __init__(self, m, angles):
        self.sites = [m.site(s).id for s in SITES]
        self.bodies = m.site_bodyid[self.sites]
        self.forces = np.zeros((4, 3))
        self.base = m.body("trunk").id
        self.angles = np.asarray(angles)

    def axes(self, d, angles=None):
        # The orientation of every nozzle is in its *own* segment frame.
        alpha = self.angles if angles is None else angles
        local = np.stack([np.sin(alpha), np.zeros(4), np.cos(alpha)], axis=1)
        return np.einsum("nij,nj->ni", d.site_xmat[self.sites].reshape(4, 3, 3), local)

    def apply(self, m, d, levels, angles=None):
        d.qfrc_applied.fill(0.0)
        self.forces = (BUDGET * levels)[:, None] * self.axes(d, angles)
        for body, force, point in zip(self.bodies, self.forces, d.site_xpos[self.sites], strict=True):
            mj.mj_applyFT(m, d, force, np.zeros(3), point, body, d.qfrc_applied)
        return float(levels @ BUDGET)


@dataclass
class Setting:
    pose: np.ndarray
    levels: np.ndarray
    angles: np.ndarray


class Fire(Controller):
    def __init__(self, m, setup, plan, steps):
        self.steps = steps
        self.frequency = 32.0 / plan.duration
        self.path = np.zeros((3, steps * 2 + 1, m.nu))
        self.path[0] = setup.pose
        if np.min(setup.levels) < -1e-9 or np.max(setup.levels) > 1.0 + 1e-9:
            raise ValueError("Invalid unidirectional engine command")
        self.command = np.clip(setup.levels, 0.0, 1.0)
        self.jets = Engines(m, setup.angles)
        self.setup(m)

    def apply_jets(self, m, d, i):
        return self.jets.apply(m, d, self.command)


class Trim:
    def __init__(self, layout=REFERENCE):
        m = self.m = dexterous(layout)
        self.d = mj.MjData(m)
        self.c = Connection(m)
        self.mass = np.empty((m.nv, m.nv))
        self.engines = Engines(m, np.zeros(4))
        self.base = self.initial()
        force = self.fields(self.base)[0]
        self.heading = force / np.linalg.norm(force)
        self.normal = np.linalg.svd(self.heading[None])[2][1:]
        self.separation = Separation(m, n=34, margin=0.10)

    def fields(self, setup):
        """Resultant, moment about moving COM, and required joint effort."""
        m, d = self.m, self.d
        d.qpos[7:] = setup.pose
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        self.engines.apply(m, d, setup.levels, setup.angles)
        torque = motor_effort(m, d, np.zeros(m.nu), self.mass)
        r = d.site_xpos[self.engines.sites] - d.subtree_com[1]
        return self.engines.forces.sum(0), np.cross(r, self.engines.forces).sum(0), torque

    def initial(self):
        samples = [self.fields(Setting(READY, u, np.zeros(4))) for u in np.eye(4)]
        F, M, Q = [np.stack(rows).T for rows in zip(*samples, strict=True)]
        sol = linprog(
            -F[0],
            A_ub=np.vstack([Q, -Q]) / THROTTLE,
            b_ub=np.full(2 * self.m.nu, 0.98),
            A_eq=M / 1.0e6,
            b_eq=np.zeros(3),
            bounds=(0, 1),
        )
        if not sol.success or np.linalg.norm(sol.x) < 1e-5:
            raise ValueError("Unable to trim at the starting posture")
        return Setting(READY, sol.x, np.zeros(4))

    def aim(self, pose, n=20):
        # Include the actual attitude change caused by the unlocked preparation.
        arc = arc_for(self.c, READY, np.tile(pose, (3, 1)), n, True, 0.5)
        return integrate(arc.geometric), arc

    def optimize(self, indices=(), gimbal=(), limit=20.0, initial=None):
        which = np.asarray(indices, dtype=int)
        tip = np.asarray(gimbal, dtype=int)
        start = self.base if initial is None else initial
        lo, hi = self.m.jnt_range[1:].T
        slack = 0.10 * (hi - lo)
        bounds = [(0.0, 1.0)] * 4 + [(lo[j] + slack[j], hi[j] - slack[j]) for j in which]
        bounds += [(-np.deg2rad(limit), np.deg2rad(limit))] * len(tip)
        x0 = np.r_[start.levels, start.pose[which], start.angles[tip]]
        cache = None

        def decode(x):
            q = READY.copy()
            a = np.zeros(4)
            q[which] = x[4 : 4 + len(which)]
            if len(tip):
                a[tip] = x[-len(tip) :]
            return Setting(q, x[:4], a)

        def evaluate(x):
            nonlocal cache
            if cache is not None and np.array_equal(x, cache[0]):
                return cache[1]
            z = decode(x)
            force, moment, tau = self.fields(z)
            R, _ = self.aim(z.pose, n=60)
            projected = R.apply(force) / 1.0e5
            cost = -projected @ self.heading
            eq = np.r_[moment / 1.0e6, self.normal @ projected]
            ineq = 0.98 - np.abs(tau) / THROTTLE
            cache = (x.copy(), (cost, eq, ineq))
            return cache[1]

        def gap(x):
            z = decode(x)
            k = np.stack([np.zeros(16), np.zeros(16), z.pose - READY])
            self.separation.offset = READY
            return self.separation.update(k)[0]

        def jac(x):
            gap(x)
            grad = np.zeros((len(self.separation.gap), len(x)))
            grad[:, 4 : 4 + len(which)] = self.separation.jac[:, 32 + which]
            return grad

        sol = minimize(
            lambda x: evaluate(x)[0],
            x0,
            method="SLSQP",
            bounds=bounds,
            constraints=[
                dict(type="eq", fun=lambda x: evaluate(x)[1]),
                dict(type="ineq", fun=lambda x: evaluate(x)[2]),
                dict(type="ineq", fun=gap, jac=jac),
            ],
            options=dict(maxiter=180, ftol=1e-11, eps=1e-6),
        )
        _, eq, ineq = evaluate(sol.x)
        if np.linalg.norm(eq) > 1e-6 or min(ineq.min(), gap(sol.x).min()) < -0.001:
            raise ValueError(f"Invalid trim {sol.message} {eq}")
        return decode(sol.x)


def burn(m, d, config, duration, steps, cap):
    m.opt.timestep = duration / steps
    m.actuator_ctrlrange[:] = [-cap, cap]
    p = Segment("burn", duration, tuple(config.pose), tuple(np.tile(config.pose, 3)), IDENTITY)
    c = Fire(m, config, p, steps)
    r = simulate(m, p, np.deg2rad(90.0), controller=c, state=d)
    d.ctrl.fill(0.0)
    d.qfrc_applied.fill(0.0)
    r.validate(closed=True, stationary=False, inertial=False)
    return r


def launch(trim, config, *, duration=DURATION, steps=1000, cap=THROTTLE, balanced=True):
    """Prepare with internal torques, fire fixed commands, reverse the shape."""
    m = trim.m
    d = mj.MjData(m)
    d.qpos[7:] = READY
    legs = []
    delta = config.pose - READY
    t = 0.0
    if np.linalg.norm(delta) > 1.0e-8:
        _, arc = trim.aim(config.pose, n=640)
        effort = arc.measures(ZERO)
        t = 1.01 * max(np.sqrt(effort["torque"] / cap), effort["rate"] / np.deg2rad(90.0))
        curve = ramp(np.linspace(0, 1, 2 * steps + 1), READY, delta, t)
        pre = run_phase(m, d, curve, t, cap)
        pre.validate(closed=False)
        legs.append(pre)
    fire = burn(m, d, config, duration, steps, cap)
    legs.append(fire)
    if t > 0.0:
        back = ramp(np.linspace(0, 1, 2 * steps + 1), config.pose, -delta, t)
        post = run_phase(m, d, back, t, cap)
        post.validate(closed=False, inertial=False)
        legs.append(post)
    a = fire.data
    speed = np.linalg.norm(a["com_vel"][-1])
    dv = a["com_vel"][-1]
    p = rotation(a["qpos"][0, 3:7])
    turn = np.rad2deg((p.inv() * rotation(a["qpos"][-1, 3:7])).magnitude())
    desired = np.rad2deg(np.arctan2(np.linalg.norm(trim.normal @ dv), trim.heading @ dv))
    residual = np.rad2deg(rotation(d.qpos[3:7]).magnitude())
    stats = dict(
        duration_s=duration + 2 * t,
        prep_s=t,
        burn_s=duration,
        delta_v_m_s=speed,
        vx_m_s=dv[0],
        vy_m_s=dv[1],
        vz_m_s=dv[2],
        direction_error_deg=desired,
        pre_turn_deg=np.rad2deg(p.magnitude()),
        burn_turn_deg=turn,
        initial_torque_Nm=np.linalg.norm(trim.fields(config)[1]),
        end_angle_deg=residual,
        end_rate_deg_s=np.rad2deg(np.linalg.norm(d.qvel[3:6])),
        end_joint_rate_deg_s=np.rad2deg(np.max(np.abs(d.qvel[6:]))),
        propellant_kg=fire.stats["propellant_kg"],
        work_J=sum(r.stats["positive_work_J"] for r in legs),
        peak_Nm=max(r.stats["requested_torque_Nm"] for r in legs),
        clearance_m=min(r.stats["min_clearance_m"] for r in legs),
        thrust_N=BUDGET @ config.levels,
        cap_Nm=cap,
        H_error_Nms=max(r.stats["H_error_Nms"] for r in legs),
        P_error_Ns=max(r.stats["P_error_Ns"] for r in legs),
    )
    if (
        balanced
        and max(desired, residual, stats["end_rate_deg_s"], stats["end_joint_rate_deg_s"]) > 0.001
    ):
        raise AssertionError(f"Bad final trim {stats}")
    return stats, legs


def plumes(trim, pose, angles, active=None, *, step=0.5, maximum=10, sectors=32, samples=81):
    """First hit in a sampled fan of possible pitch settings and exhaust angles.

    Exclude the mount link, include every other solid. Ignores plume dynamics,
    start/stop transients, radiation and the interior of the engine housing.
    The local XZ sweep is continuous. Scan from min to max, including endpoints.
    """
    m, d, jets = trim.m, trim.d, trim.engines
    d.qpos[7:] = pose
    d.qvel.fill(0)
    mj.mj_forward(m, d)
    if active is None:
        active = np.ones(4, dtype=bool)
    angles = np.atleast_2d(angles)
    a = np.arange(sectors) * 2 * np.pi / sectors
    offsets = np.arange(0, maximum + step / 2, step)
    candidate = dict(
        first_hit_deg=None,
        nozzle="",
        shell="",
        distance_m=None,
        sampled_to_deg=float(maximum),
        radial_step_deg=step,
        sectors=sectors,
        gimbal_samples=samples if len(angles) > 1 else 1,
    )
    for col, (site, b) in enumerate(zip(jets.sites, jets.bodies, strict=True)):
        if not active[col]:
            continue
        u = np.linspace(angles[:, col].min(), angles[:, col].max(), candidate["gimbal_samples"])
        mat = d.site_xmat[site].reshape(3, 3)
        x = np.column_stack([np.sin(u), np.zeros_like(u), np.cos(u)]) @ mat.T
        y = np.broadcast_to(mat[:, 1], x.shape)
        z = np.cross(x, y)
        circle = np.cos(a)[:, None, None] * y + np.sin(a)[:, None, None] * z
        for h in offsets:
            if candidate["first_hit_deg"] is not None and h >= candidate["first_hit_deg"]:
                break
            t = np.deg2rad(h)
            rays = -np.cos(t) * x - np.sin(t) * (circle if h else circle[:1])
            rays = np.ascontiguousarray(rays.ravel())
            count = rays.size // 3
            hits = np.empty(count, dtype=np.int32)
            dist = np.empty(count)
            mj.mj_multiRay(m, d, d.site_xpos[site], rays, None, 1, b, hits, dist, None, count, 100.0)
            if (dist >= 0).any():
                idx = np.argmin(np.where(dist >= 0, dist, np.inf))
                candidate.update(
                    first_hit_deg=float(h),
                    nozzle=m.site(site).name,
                    shell=m.geom(hits[idx]).name,
                    distance_m=float(dist[idx]),
                )
                break
    return candidate
