"""Can the four one-way engines turn without translating the COM?

The two nonnegative coefficients for a nozzle are coordinates on the edges
of one gimbal cone. Their vector sum specifies *one* throttle and *one* angle.
No negative thrust, force at the COM, or independent torque is allowed.
"""

import mujoco as mj
import numpy as np
from scipy.optimize import linprog

from .continuation import READY, Segment
from .dynamics import Controller, motor_effort
from .propulsion import BUDGET, THROTTLE, Engines
from .release import ramp, run_phase
from .simulate import simulate
from .spatial import IDENTITY, ZERO, rotation


def folded(degrees):
    q = READY.copy()
    q[8:] = np.tile(np.deg2rad(degrees), 2)
    return q


class Cone:
    def __init__(self, trim, pose, angle=20.0):
        self.pose = pose
        self.trim = trim
        m, d = trim.m, trim.d
        self.angle = np.deg2rad(angle)
        self.engines = jets = Engines(m, np.zeros(4))
        d.qpos[7:] = pose
        d.qvel.fill(0.0)
        mj.mj_forward(m, d)
        rays = np.stack([jets.axes(d, x * np.ones(4)) for x in [-self.angle, self.angle]], axis=1)
        offset = d.site_xpos[jets.sites] - d.subtree_com[1]
        M = np.cross(offset[:, None, :], rays)
        self.rays = rays
        self.G = np.concatenate([rays, M], axis=-1).reshape(8, 6).T
        self.I = trim.c.matrices(pose[None])[0, :, :3]

    def allocate(self, torque):
        # Solve in kN. Positive coefficients may grow with 1/T². Actual
        # throttle limits are enforced when sizing T, then again during flight.
        sol = linprog(np.ones(8), A_eq=self.G, b_eq=np.r_[np.zeros(3), torque / 1.0e3], bounds=(0, None))
        if not sol.success:
            raise ValueError("This cone cannot generate the requested pure couple")
        w = sol.x.reshape(4, 2) * 1.0e3
        if np.linalg.norm(self.G @ w.ravel() - np.r_[np.zeros(3), torque]) > 1e-4:
            raise ValueError("Inaccurate force allocation")
        return w

    def mode(self, e):
        h = self.I @ e
        self.maps = np.array([self.allocate(v) for v in (h, -h, np.cross(e, h))])
        self.rv = e
        return self

    def schedule(self, s, smoothing=1.0):
        """Cosine speed pulse with bounded slew through the sign change."""
        f = 1.0 - np.cos(2 * np.pi * s)
        df = 2.0 * np.pi * np.sin(2 * np.pi * s)
        envelope = np.hypot(df, smoothing * f * f)
        blend = np.stack([0.5 * (envelope + df), 0.5 * (envelope - df), f * f], axis=-1)
        w = np.einsum("...k,kij->...ij", blend, self.maps)
        parallel = np.cos(self.angle) * w.sum(-1)
        lateral = np.sin(self.angle) * (w[..., 1] - w[..., 0])
        ang = np.arctan2(lateral, parallel)
        levels = np.hypot(parallel, lateral) / BUDGET
        return f, levels, ang

    def screen(self, angles):
        """Reject an exhaust centerline that strikes another rigid link."""
        m, d, jets = self.trim.m, self.trim.d, self.engines
        d.qpos[7:] = self.pose
        d.qvel.fill(0.0)
        mj.mj_fwdPosition(m, d)
        for u in angles:
            directions = jets.axes(d, u)
            for j, b, v in zip(jets.sites, jets.bodies, directions, strict=True):
                geom = np.array([-1], np.int32)
                dist = mj.mj_ray(m, d, d.site_xpos[j], -v, None, 1, b, geom)
                if dist >= 0:
                    raise ValueError(f"{m.site(j).name} exhaust intersects {m.geom(geom[0]).name}")

    def size(self, cap=THROTTLE, rate=90.0, n=800, smoothing=1.0):
        m, d, jets = self.trim.m, self.trim.d, self.engines
        grid = np.linspace(0.0, 1.0, n + 1)
        f, levels, angles = self.schedule(grid, smoothing)
        d.qpos[7:] = self.pose
        mj.mj_fwdPosition(m, d)
        torque = 0.0
        for v, u, b in zip(f, levels, angles, strict=True):
            d.qvel[3:6] = self.rv * v
            mj.mj_fwdVelocity(m, d)
            jets.apply(m, d, u, b)
            effort = motor_effort(m, d, np.zeros(m.nu), self.trim.mass)
            torque = max(torque, np.max(np.abs(effort)))
        d.qvel.fill(0.0)
        # At either exact endpoint the nozzle is off. Set its angle to the
        # limiting direction for that end of the command.
        slew = 0.0
        for j in range(4):
            active = levels[:, j] > 1.0e-10
            if np.count_nonzero(active) > 1:
                slew = max(slew, np.max(np.abs(np.diff(angles[active, j]) / np.diff(grid[active]))))
        self.screen(angles[1:-1])
        T = 1.01 * max(np.sqrt(levels.max()), np.sqrt(torque / cap), slew / np.deg2rad(rate))
        return float(T), dict(
            maximum_gimbal_deg=np.rad2deg(np.abs(angles[1:-1]).max()),
            slew_deg_s=np.rad2deg(slew / T),
            max_throttle=levels.max() / T**2,
            predicted_torque_Nm=torque / T**2,
        )


class Pulse(Controller):
    def __init__(self, m, cone, T, n, smoothing):
        self.steps = n
        self.path = np.zeros((3, 2 * n + 1, m.nu))
        self.path[0] = cone.pose
        self.frequency = 32.0 / T
        self.jets = cone.engines
        _, levels, self.angles = cone.schedule(np.linspace(0.0, 1.0, 2 * n + 1), smoothing)
        self.levels = levels / T**2
        if np.max(self.levels) > 1.0 + 1e-8 or np.min(self.levels) < 0.0:
            raise ValueError("Out of bounds throttle")
        if np.max(np.abs(self.angles)) > cone.angle + 1e-7:
            raise ValueError("Out of bounds deflection")
        self.setup(m)

    def apply_jets(self, m, d, i):
        return self.jets.apply(m, d, self.levels[i], self.angles[i])


def maneuver(trim, pose, target, *, n=1600, cap=THROTTLE, smoothing=1.0, angle=20.0, dwell=2.0):
    m = trim.m
    prep, arc = trim.aim(pose, 640)
    effort = arc.measures(ZERO)
    t = 1.01 * max(np.sqrt(effort["torque"] / cap), effort["rate"] / np.deg2rad(90.0))
    e = (prep.inv() * target * prep).as_rotvec()
    cone = Cone(trim, pose, angle).mode(e)
    T, stats = cone.size(cap, n=2 * n, smoothing=smoothing)
    d = mj.MjData(m)
    d.qpos[7:] = READY
    delta = pose - READY
    ref = ramp(np.linspace(0, 1, 2 * n + 1), READY, delta, t)
    pre = run_phase(m, d, ref, t, cap)
    pre.validate(closed=False)
    m.opt.timestep = T / n
    m.actuator_ctrlrange[:] = [-cap, cap]
    plan = Segment("one_way", T, tuple(pose), tuple(np.tile(pose, 3)), IDENTITY)
    pulse = Pulse(m, cone, T, n, smoothing)
    flight = simulate(m, plan, np.deg2rad(90.0), controller=pulse, state=d)
    flight.validate()
    flight.data["angles_deg"] = np.rad2deg(pulse.angles[::2])
    flight.data["throttle"] = pulse.levels[::2]
    ref = ramp(np.linspace(0, 1, 2 * n + 1), pose, -delta, t)
    post = run_phase(m, d, ref, t, cap)
    post.validate(closed=False)
    # Coast the very same state after restoring the joints.
    err = []
    rate = []
    m.opt.timestep = dwell / 400
    for i in range(41):
        err.append(np.rad2deg((target.inv() * rotation(d.qpos[3:7])).magnitude()))
        rate.append(np.rad2deg(np.linalg.norm(d.qvel[3:6])))
        if i < 40:
            mj.mj_step(m, d, nstep=10)
    run = [pre, flight, post]
    a = flight.data
    net = np.linalg.norm(a["jet_force"].reshape(-1, 4, 3).sum(1), axis=1)
    drift = max(np.max(np.linalg.norm(r.data["com"] - pre.data["com"][0], axis=1)) for r in run)
    joint = np.rad2deg(np.max(np.abs(d.qpos[7:] - READY)))
    if max(max(err), max(rate), joint) > 0.001 or net.max() > 1.0e-5 or drift > 1.0e-4:
        raise AssertionError(f"Propagation mismatch {max(err), max(rate), joint, net.max(), drift}")
    stats.update(
        prep_s=t,
        pulse_s=T,
        duration_s=T + 2 * t,
        propellant_kg=flight.stats["propellant_kg"],
        work_J=sum(r.stats["positive_work_J"] for r in run),
        peak_Nm=max(r.stats["requested_torque_Nm"] for r in run),
        gap_m=min(r.stats["min_clearance_m"] for r in run),
        max_net_N=net.max(),
        max_drift_m=drift,
        hold_error_deg=max(err),
        hold_omega_deg_s=max(rate),
        hold_s=dwell,
        closure_deg=joint,
        leg_deg=np.rad2deg(pose[8:12]).tolist(),
        smoothing=smoothing,
        cone_deg=angle,
        angle_deg=np.rad2deg(target.magnitude()),
        force_error_Ns=flight.stats["P_error_Ns"],
    )
    return stats, run
