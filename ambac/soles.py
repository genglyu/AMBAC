"""Twenty driven hinges and four one-way propulsion groups.

The foot is split out of its old shank inertia. Each pair of outlets on the
bottom of a foot is represented by its resultant, normal to the sole. Backpack
pitch is a mounting parameter. There are no active calf or RCS forces here.
"""

from dataclasses import dataclass
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.optimize import minimize

from .constrained import Separation
from .dynamics import Controller, motor_effort
from .origin import MAIN, READY, SHIN, Layout, combine, dexterous_xml, num, parts
from .propulsion import BUDGET, Engines, plumes
from .release import ramp
from .simulate import simulate
from .spatial import ZERO, Arc, Connection, integrate, rotation

SOLES = ("plantar_l", "plantar_r")
HOME = np.r_[READY[:12], 0.0, 0.0, READY[12:], 0.0, 0.0]
ANKLE_IDS = [12, 13, 18, 19]
LIFT16 = [i for i in range(20) if i not in ANKLE_IDS]
LEVEL = np.ones(4)
CENTERS = np.array([0.8, 0, -1.60])
CAP = 1.0e5
REFERENCE = Layout()


def xml(layout=REFERENCE, pitch=30.0):
    root = ET.fromstring(dexterous_xml(layout))
    root.set("model", "O-20 articulated sole test")
    blocks = parts(layout)
    b = np.deg2rad(pitch)
    for tag, sign in (("l", 1), ("r", -1)):
        main = root.find(f".//site[@name='main_{tag}']")
        main.set("zaxis", num([np.sin(b), 0.0, np.cos(b)]))
        shin = root.find(f".//body[@name='shin_{tag}']")
        mass = [x for x in blocks if x["link"] == "shin_" + tag]
        foot = next(x for x in mass if x["label"] == "foot")
        kg, c, I = combine([x for x in mass if x is not foot])
        node = shin.find("inertial")
        node.set("mass", str(kg))
        node.set("pos", num(c))
        node.set("fullinertia", num(I[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]))
        shin.find(f"geom[@name='lower_{tag}']").set("fromto", "0 0 -1.74 0 0 -3.87")
        ankle = ET.SubElement(shin, "body", name="foot_" + tag, pos=num([0.0, 0.0, -SHIN]))
        dims = np.asarray(foot["dimensions_m"])
        diag = foot["kg"] / 12 * (dims @ dims - dims * dims)
        ET.SubElement(
            ankle,
            "inertial",
            mass=str(foot["kg"]),
            pos=num(np.asarray(foot["center_m"]) + [0, 0, SHIN]),
            diaginertia=num(diag),
        )
        ET.SubElement(ankle, "joint", name="ankle_roll_" + tag, axis=num([sign, 0, 0]), range="-42 42")
        ET.SubElement(ankle, "joint", name="ankle_pitch_" + tag, axis="0 1 0", range="-65 78")
        sole = shin.find(f"geom[@name='sole_{tag}']")
        shin.remove(sole)
        sole.set("pos", num([0.8, 0, -0.93]))
        ankle.append(sole)
        ET.SubElement(ankle, "site", name="plantar_" + tag, pos=num(CENTERS))
    motors = root.find("actuator")
    motors.clear()
    for joint in root.findall("./worldbody//joint"):
        name = joint.get("name")
        ET.SubElement(motors, "motor", name=name, joint=name)
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"


def model(layout=REFERENCE, pitch=30.0):
    m = mj.MjModel.from_xml_string(xml(layout, pitch))
    if m.nu != 20 or [m.actuator(i).name for i in ANKLE_IDS] != [
        "ankle_roll_l",
        "ankle_pitch_l",
        "ankle_roll_r",
        "ankle_pitch_r",
    ]:
        raise AssertionError("Unexpected joint order")
    return m


class Four(Engines):
    def __init__(self, m):
        super().__init__(m, np.zeros(4))
        self.sites = [m.site(tag).id for tag in MAIN + SOLES]
        self.bodies = m.site_bodyid[self.sites]


def direction(pitch):
    b = np.deg2rad(pitch)
    return np.array([np.sin(b), 0.0, np.cos(b)])


def parallel_center_bound(m):
    """Mass-weighted thrust center minus COM as a sum of link-fixed vectors.

    D = c_trunk + sum_j R_j c_j. Projecting onto any unit vector normal to
    thrust bounds the attainable line offset by the reverse triangle inequality.
    This bound even allows independently orienting all the links.
    """
    w = -m.body_mass.copy() / m.body_mass.sum()
    c = w[:, None] * m.body_ipos
    for site, f in zip(MAIN + SOLES, BUDGET / BUDGET.sum(), strict=True):
        j = m.site(site).id
        i = m.site_bodyid[j]
        w[i] += f
        c[i] += f * m.site_pos[j]
    for b in range(m.nbody - 1, 1, -1):
        parent = m.body_parentid[b]
        c[parent] += w[b] * m.body_pos[b]
        w[parent] += w[b]
    if abs(w[1]) > 1e-9:
        raise AssertionError("Net translation did not cancel")
    return c[1], np.linalg.norm(c[2:], axis=1).sum()


@dataclass
class Action:
    name: str
    duration: float
    q0: tuple
    motion: str = "spatial"
    mount: str = "off"
    cycles: int = 1
    spin: tuple = ZERO


class Drive(Controller):
    def __init__(self, m, T, ref, levels):
        self.steps = (ref.shape[1] - 1) // 2
        self.frequency = 32.0 / T
        self.path = ref
        self.jets = Four(m)
        self.levels = levels
        self.setup(m)

    def apply_jets(self, m, d, i):
        return self.jets.apply(m, d, self.levels)


class Rig:
    def __init__(self, pitch=30.0, layout=REFERENCE):
        self.layout = layout
        self.pitch = pitch
        self.m = m = model(layout, pitch)
        self.c = Connection(m)
        self.d = mj.MjData(m)
        self.engines = Four(m)
        self.mass = np.empty((m.nv, m.nv))
        self.axis = direction(pitch)
        self.side = np.stack([direction(pitch + 90), [0.0, 1.0, 0.0]])
        self.low, self.high = m.jnt_range[1:].T
        self.offset, self.radius = parallel_center_bound(m)

    def bound(self):
        return max(0.0, np.linalg.norm(self.side @ self.offset) - self.radius)

    def fields(self, q, u=LEVEL):
        m, d, e = self.m, self.d, self.engines
        d.qpos[7:] = q
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        e.apply(m, d, u)
        r = d.site_xpos[e.sites] - d.subtree_com[1]
        tau = motor_effort(m, d, np.zeros(m.nu), self.mass)
        return e.forces.sum(0), np.cross(r, e.forces).sum(0), tau

    def parallel(self, q):
        """Solve ankle pitch/roll for each sole in its own shank axes."""
        m, d = self.m, self.d
        q = q.copy()
        d.qpos[7:] = q
        mj.mj_fwdKinematics(m, d)
        for tag, i, sign in (("l", 12, 1), ("r", 18, -1)):
            x, y, z = d.xmat[m.body("shin_" + tag).id].reshape(3, 3).T @ self.axis
            q[i] = -sign * np.arctan2(y, z)
            q[i + 1] = np.arctan2(x, np.hypot(y, z))
        return q

    def arc(self, q, n=60, start=HOME):
        ref = ramp(np.linspace(0, 1, n + 1), start, q - start, 1.0)
        return Arc(self.c, np.tile(q, (3, 1)), n, trajectory=ref)

    def tune(
        self,
        *,
        parallel=True,
        full=False,
        aim=True,
        cap=CAP,
        seed=None,
        reserve=0.045,
        penalty=0.005,
        goal=None,
        lock_ankles=False,
        lock_legs=False,
        rate=90.0,
        delay=0.0,
        seed_levels=None,
        iterations=160,
        aim_samples=60,
        start=HOME,
    ):
        """Solve shape, optional throttles, no pitch trim torques and inertial aim."""
        if not parallel and full:
            raise ValueError("Use throttled optimization for general trim")
        m, d, e = self.m, self.d, self.engines
        target = self.axis if goal is None else np.asarray(goal)
        normal = np.linalg.svd(target[None])[2][1:]
        q0 = np.array(start)
        lo = self.low + reserve * (self.high - self.low)
        hi = self.high - reserve * (self.high - self.low)
        x0 = q0.copy()
        x0[[8, 14]] = np.deg2rad(max(-15.0, self.pitch * 0.50 - 32))
        x0[[11, 17]] = np.deg2rad(45.0)
        if seed is not None:
            x0 = seed.copy()
        if parallel:
            x0 = self.parallel(x0)
        x0 = np.clip(x0, lo, hi)
        frozen = list(range(8, 20)) if lock_legs else ANKLE_IDS if lock_ankles else []
        varying = np.delete(np.arange(20), frozen)
        initial = x0[varying]
        bounds = list(zip(lo[varying], hi[varying], strict=True))
        if not full:
            bounds.extend([(0.0, 1.0)] * 4)
            levels = [0.25, 0.18, 0.76, 0.72] if seed_levels is None else seed_levels
            initial = np.r_[initial, levels]
        if delay:
            guess = self.arc(x0, 40, start=q0).measures(ZERO)
            initial = np.r_[
                initial, max(0.15, np.sqrt(guess["torque"] / cap), guess["rate"] / np.deg2rad(rate))
            ]
            bounds.append((0.015, 30.0))
        h = ramp(np.linspace(0, 1, 72), np.zeros(1), np.ones(1), 1)[0]
        coll = Separation(m, margin=0.080, basis=h, offset=(1 - h) * q0)
        cache = None

        def decode(x):
            q = q0.copy()
            q[varying] = x[: len(varying)]
            u = LEVEL if full else x[len(varying) : len(varying) + 4]
            return q, u

        def evaluate(x):
            nonlocal cache
            if cache is not None and np.array_equal(x, cache[0]):
                return cache[1]
            q, u = decode(x)
            F, M, Q = self.fields(q, u)
            axes = e.axes(d)[2:]
            P = integrate(self.arc(q, aim_samples, start=q0).geometric)
            axis = self.axis if parallel else F / 1e5
            heading = P.apply(axis)
            if parallel:
                eq = np.r_[(axes @ self.side.T).ravel(), self.side @ M / 1.0e6]
            else:
                eq = M / 1.0e6
            if aim:
                eq = np.r_[eq, normal @ heading]
            ineq = np.r_[0.982 - abs(Q) / cap, heading @ target - 0.12]
            if parallel:
                ineq = np.r_[ineq, axes @ self.axis - 0.25]
            shift = (q - q0) / np.deg2rad(90)
            loss = penalty * (shift @ shift)
            if not full:
                loss -= ((P.apply(F) @ target) if aim else np.linalg.norm(F)) / BUDGET.sum()
            elif not delay:
                loss /= penalty
            if delay:
                arc = self.arc(q, 16, start=q0)
                tau = arc.effort(np.zeros(3))[0]
                T = x[-1]
                ineq = np.r_[
                    ineq,
                    1.0 - np.abs(tau).max(0) / (cap * T * T),
                    1.0 - np.abs(arc.v).max(0) / (np.deg2rad(rate) * T),
                ]
                loss += delay * T
            cache = (x.copy(), (loss, eq, ineq))
            return cache[1]

        def gap(x):
            return coll.update(decode(x)[0][None])[0]

        def jac(x):
            gap(x)
            return np.pad(coll.jac[:, varying], ((0, 0), (0, len(x) - len(varying))))

        opt = minimize(
            lambda x: evaluate(x)[0],
            initial,
            method="SLSQP",
            bounds=bounds,
            constraints=[
                dict(type="eq", fun=lambda x: evaluate(x)[1]),
                dict(type="ineq", fun=lambda x: evaluate(x)[2]),
                dict(type="ineq", fun=gap, jac=jac),
            ],
            options=dict(ftol=2e-11, eps=1e-6, maxiter=iterations),
        )
        value, err, lim = evaluate(opt.x)
        if np.max(abs(err)) > 1e-6 or lim.min() < -1.0e-4 or gap(opt.x).min() < -0.015:
            raise ValueError(
                f"Trim rejected {opt.message} {np.max(abs(err)):.4f} {lim.min():.4f} {gap(opt.x).min():.4f}"
            )
        return decode(opt.x)


def fly(
    rig,
    q,
    u,
    *,
    T=0.6,
    cap=CAP,
    rate=90.0,
    steps=1200,
    coast=2.0,
    trim=True,
    start=HOME,
    target=None,
    return_shape=False,
    power_limit=None,
    state=None,
):
    """Prepare, fire, coast or recover the posture on a single free base."""
    m = rig.m
    d = mj.MjData(m) if state is None else state
    if state is None:
        d.qpos[7:] = start
    elif np.max(abs(d.qpos[7:] - start)) > 1.0e-8 or np.max(abs(d.qvel[3:])) > 1.0e-6:
        raise ValueError("Boost must inherit the actual stopped posture")
    m.actuator_ctrlrange[:] = [-cap, cap]
    runs = []
    if not 0 < T or np.max(u) > 1.0 + 1e-8 or min(u) < -1e-8:
        raise ValueError("Invalid firing command")
    u = np.clip(u, 0.0, 1.0)

    def phase(tag, ref, dt, val, stationary=True, inertial=True, closed=False):
        m.opt.timestep = dt / steps
        p = Action(tag, dt, tuple(d.qpos[7:]))
        controller = Drive(m, dt, ref, val)
        r = simulate(m, p, np.deg2rad(rate), controller=controller, state=d)
        r.validate(closed=closed, stationary=stationary, inertial=inertial and state is None)
        if inertial and state is not None:
            a = r.data
            miss = a["com"] - a["com"][0] - a["t"][:, None] * a["com_vel"][0]
            if np.linalg.norm(miss, axis=1).max() > 1e-5:
                raise AssertionError("Spurious COM acceleration during preparation")
        d.ctrl.fill(0.0)
        d.qfrc_applied.fill(0.0)
        runs.append(r)
        return r

    s = np.linspace(0.0, 1.0, 2 * steps + 1)
    t = 0.0
    if np.linalg.norm(q - start) > 1.0e-7:
        arc = rig.arc(q, 640, start)
        est = arc.measures(ZERO)
        t = 1.012 * max(
            np.sqrt(est["torque"] / cap),
            est["rate"] / np.deg2rad(rate),
            np.cbrt(est["peak_power"] / power_limit) if power_limit else 0.0,
        )
        phase("prepare", ramp(s, start, q - start, t), t, np.zeros(4))
    fire = phase("boost", ramp(s, q, q * 0, T), T, u, stationary=trim, inertial=False, closed=True)
    a = fire.data
    actual = rotation(a["qpos"][0, 3:7])
    goal = rig.axis if target is None else target
    dv = a["com_vel"][-1] - a["com_vel"][0]
    F = a["jet_force"][0].reshape(4, 3)
    components = np.linalg.norm(F, axis=1)
    f = F.sum(0)
    net = np.linalg.norm(f)
    r = a["jet_position"][0].reshape(4, 3) - a["com"][0]
    moment = np.cross(r, F).sum(0)
    alpha = np.rad2deg(
        np.arccos(np.clip((F @ actual.apply(rig.axis)) / np.maximum(components, 1.0e-8), -1.0, 1.0))
    )
    error = np.rad2deg(np.arctan2(np.linalg.norm(np.cross(dv, goal)), dv @ goal))
    alpha[components < 1.0e-8] = 0.0
    turn = np.rad2deg((actual.inv() * rotation(a["qpos"][-1, 3:7])).magnitude())
    if return_shape and t:
        phase("restore", ramp(s, q, start - q, t), t, np.zeros(4), inertial=False)
    cutoff = rotation(d.qpos[3:7])
    hist = [np.r_[0.0, d.qpos, d.qvel]]
    m.opt.timestep = coast / 800
    for j in range(40):
        mj.mj_step(m, d, nstep=20)
        hist.append(np.r_[(j + 1) * coast / 40, d.qpos, d.qvel])
    hold = np.array(hist)
    drift = np.rad2deg((cutoff.inv() * rotation(hold[:, 4:8])).magnitude()).max()
    omega = np.rad2deg(np.linalg.norm(hold[:, m.nq + 4 : m.nq + 7], axis=1)).max()
    joints = np.rad2deg(np.max(abs(hold[:, 8 : m.nq + 1] - hold[0, 8 : m.nq + 1])))
    if np.any(d.warning.number):
        raise AssertionError("Numerical issue during unpowered coast")
    near = plumes(rig, q, np.zeros(4), u > 1.0e-7)
    gap = min(x.stats["min_clearance_m"] for x in runs)
    if trim and max(omega, drift, turn, error, joints) > 1e-3:
        raise AssertionError(f"Missed trim {omega, drift, turn, error, joints}")
    stats = dict(
        pitch_deg=rig.pitch,
        trimmed=trim,
        prep_s=t,
        burn_s=T,
        total_s=t * (1 + int(return_shape)) + T,
        peak_thrust_N=components.sum(),
        net_thrust_N=net,
        projected_N=f @ goal,
        thrust_efficiency=net / components.sum(),
        budget_fraction=net / BUDGET.sum(),
        mass_kg=m.body_mass.sum(),
        angle_l_deg=alpha[2],
        angle_r_deg=alpha[3],
        moment_Nm=np.linalg.norm(moment),
        arm_m=np.linalg.norm(moment) / net,
        parallel_bound_m=rig.bound(),
        delta_v_m_s=np.linalg.norm(dv),
        along_m_s=dv @ goal,
        cross_m_s=np.linalg.norm(np.cross(dv, goal)),
        direction_error_deg=error,
        pre_turn_deg=np.rad2deg(actual.magnitude()),
        burn_turn_deg=turn,
        cutoff_rate_deg_s=fire.stats["final_omega_deg_s"],
        coast_s=coast,
        coast_drift_deg=drift,
        coast_omega_deg_s=omega,
        coast_joint_deg=joints,
        propellant_kg=fire.stats["propellant_kg"],
        work_J=sum(x.stats["positive_work_J"] for x in runs),
        peak_Nm=max(x.stats["requested_torque_Nm"] for x in runs),
        hold_torque_Nm=fire.stats["requested_torque_Nm"],
        peak_rate_deg_s=max(x.stats["peak_rate_deg_s"] for x in runs),
        peak_power_W=max(x.stats["stage_peak_power_W"] for x in runs),
        cap_Nm=cap,
        rate_deg_s=rate,
        clearance_m=gap,
        slack_fraction=np.min(np.minimum(q - rig.low, rig.high - q) / (rig.high - rig.low)),
        H_error_Nms=max(x.stats["H_error_Nms"] for x in runs),
        P_error_Ns=max(x.stats["P_error_Ns"] for x in runs),
        energy_error_J=max(x.stats["energy_error_J"] for x in runs),
        **near,
    )
    if power_limit and stats["peak_power_W"] > power_limit * 1.00001:
        raise AssertionError("Exceeded available shaft power")
    return stats, runs, hold
