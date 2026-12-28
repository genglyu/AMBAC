"""One irreversible latch event. Keep both bodies, their momenta and energy.

Before separation the payload is part of the left forearm inertia. Afterwards a
second free rigid body inherits the shield COM velocity and angular velocity.
No ejector or instantaneous impulse is applied. Both plants are integrated.
"""

from dataclasses import dataclass, replace
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

from .continuation import HI, LO, READY, D, Segment, readiness
from .dynamics import Controller
from .flight import PodCluster
from .origin import Layout, dexterous, dexterous_xml, num, parts
from .simulate import simulate
from .spatial import IDENTITY, Connection, quaternion, rotation

REFERENCE = Layout()
CAP = 1.0e5
RATE = 90.0


def minus_shield(layout):
    if layout.carry != "arm" or layout.shield <= 0:
        raise ValueError("The latch must hold one shield")
    return replace(layout, shield=0.0, gross=layout.gross - layout.shield)


def ramp(s, q0, delta, T):
    s = np.asarray(s)
    h = np.stack(
        [
            s**3 * (10 + s * (-15 + 6 * s)),
            30 * s**2 * (1 - s) ** 2 / T,
            60 * s * (1 - s) * (1 - 2 * s) / T**2,
        ]
    )
    ref = h[..., None] * delta
    ref[0] += q0
    return ref


def block(layout):
    return next(p for p in parts(layout) if p["label"] == "shield")


def radial_rates(speed, q0=READY, layout=REFERENCE, damping=0.0):
    """Release along the system COM ray with no spin in an inertial frame.

    Eliminate translation using the combined COM and rotation using H=0.
    At the release pose, solve the remaining six shield velocity constraints.
    """
    m = dexterous(layout)
    d = spin_in(m, q0, np.zeros(3))
    mj.mj_forward(m, d)
    g = m.geom("shield").id
    c = Connection(m)
    ib = c.matrices(q0[None])[0]
    A = -np.linalg.solve(ib[:, :3], ib[:, 3:])
    jp, jr, jc = np.zeros((3, 3, m.nv))
    mj.mj_jac(m, d, jp, jr, d.geom_xpos[g], m.geom_bodyid[g])
    mj.mj_jacSubtreeCom(m, d, jc, 1)
    jac = np.vstack([jp - jc, jr])
    K = jac[:, 3:6] @ A + jac[:, 6:]
    e = d.geom_xpos[g] - d.subtree_com[1]
    desired = np.r_[e * (speed / np.linalg.norm(e)), np.zeros(3)]
    M = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, M)
    inertia = M[6:, 6:] - M[6:, :6] @ np.linalg.solve(M[:6, :6], M[:6, 6:])
    W = np.eye(D) + damping * (inertia.T @ inertia / 1.0e8)
    weight = np.linalg.solve(W, K.T)
    rates = weight @ np.linalg.solve(K @ weight, desired)
    if np.linalg.norm(K @ rates - desired) > 1.0e-9:
        raise ValueError("No radial solution")
    return rates


def preload(s, q0, rates, T):
    """Pass through q0 at mid-sweep with the chosen rates, rest at both ends."""
    u = np.polynomial.Polynomial([0.0, 1.0])
    f = 64 * u**3 * (1 - u) ** 3 * (u - 0.5)
    y = np.stack([f(s) * T, f.deriv()(s), f.deriv(2)(s) / T])[..., None] * rates
    y[0] += q0
    return y


def detached(layout, compound=False, *, hull_xml=None):
    if hull_xml is not None:
        root = ET.fromstring(hull_xml)
    elif compound:
        root = ET.fromstring(dexterous_xml(minus_shield(layout)))
    else:
        root = ET.fromstring('<mujoco><option gravity="0 0 0" integrator="RK4"/><worldbody/></mujoco>')
    part = block(layout)
    body = ET.SubElement(root.find("worldbody"), "body", name="released")
    ET.SubElement(body, "freejoint", name="free_plate")
    dims = np.array(part["dimensions_m"])
    inertia = part["kg"] * (np.sum(dims**2) - dims**2) / 12
    ET.SubElement(body, "inertial", pos="0 0 0", mass=str(part["kg"]), diaginertia=num(inertia))
    ET.SubElement(
        body, "geom", name="plate", type="box", size=num(0.5 * dims), contype="0", conaffinity="0"
    )
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def inspect(m, d, origin):
    mj.mj_forward(m, d)
    mj.mj_subtreeVel(m, d)
    mj.mj_energyVel(m, d)
    center = d.subtree_com[1].copy()
    p = d.subtree_linvel[1] * m.body_mass.sum()
    h = d.subtree_angmom[1].copy()
    return dict(C=center, P=p, H=h + np.cross(center - origin, p), spin=h, K=float(d.energy[1]))


def release(loaded, state, bare, plate):
    """Change topology while preserving all spatial velocities exactly."""
    frame = loaded.geom("shield").id
    mj.mj_forward(loaded, state)
    ref = state.subtree_com[1].copy()
    left = inspect(loaded, state, ref)
    main = mj.MjData(bare)
    main.time = state.time
    main.qpos[:] = state.qpos
    main.qvel[:] = state.qvel
    payload = mj.MjData(plate)
    payload.time = state.time
    payload.qpos[:3] = state.geom_xpos[frame]
    R = Rot.from_matrix(state.geom_xmat[frame].reshape(3, 3))
    payload.qpos[3:] = quaternion(R)
    velocity = np.zeros(6)
    mj.mj_objectVelocity(loaded, state, mj.mjtObj.mjOBJ_GEOM, frame, velocity, 0)
    payload.qvel[:3] = velocity[3:]
    payload.qvel[3:] = R.inv().apply(velocity[:3])
    after = inspect(bare, main, ref)
    free = inspect(plate, payload, ref)
    errors = {k: float(np.linalg.norm(after[k] + free[k] - left[k])) for k in ("P", "H", "K")}
    jump = np.linalg.norm(
        (after["C"] * bare.body_mass.sum() + free["C"] * plate.body_mass.sum()) / loaded.body_mass.sum()
        - ref
    )
    if max(errors.values()) > 2e-4 or jump > 1e-9:
        raise AssertionError(
            f"Spurious latch impulse or kinetic-energy jump {errors}, COM discontinuity {jump}"
        )
    return main, payload, dict(before=left, hull=after, plate=free, residual=errors, com_jump_m=jump)


class Sweep(Controller):
    def __init__(self, m, plan, trajectory):
        self.path = trajectory
        self.steps = (trajectory.shape[1] - 1) // 2
        self.frequency = 32.0 / plan.duration
        self.jets = PodCluster(m, plan)
        self.setup(m)

    def apply_jets(self, m, d, i):
        d.qfrc_applied.fill(0.0)
        return 0.0


def run_phase(m, d, ref, T, cap=CAP):
    n = (ref.shape[1] - 1) // 2
    m.opt.timestep = T / n
    m.actuator_ctrlrange[:] = [-cap, cap]
    p = Segment("release", T, tuple(d.qpos[7:]), tuple(np.tile(ref[0, -1], 3)), IDENTITY)
    c = Sweep(m, p, ref)
    r = simulate(m, p, np.deg2rad(RATE), controller=c, state=d)
    d.ctrl.fill(0.0)
    d.qfrc_applied.fill(0.0)
    return r


def spin_in(m, q0, omega):
    d = mj.MjData(m)
    d.qpos[7:] = q0
    d.qvel[3:6] = np.asarray(omega)
    mj.mj_fwdKinematics(m, d)
    d.qvel[:3] = -np.cross(omega, d.subtree_com[1] - d.qpos[:3])
    return d


def compatible_spin(full, core, q0, delta, T, fraction=0.5, n=240):
    """Backward solve for the incoming spin that this gesture can unload.

    At the handover require H_hull=0. Then integrate body-frame H' = H x w
    backwards on the *loaded* system. The result is a shooting seed for a
    forward, unconstrained two-body simulation, never a state correction.
    """
    q, v = ramp(np.linspace(0, fraction, 2 * n + 1), q0, delta, T)[:2]
    Ic, bc = core.momentum(q[-1:], v[-1:])
    omega = -np.linalg.solve(Ic[0], bc[0])
    I, b = full.momentum(q, v)
    H = I[-1] @ omega + b[-1]
    inv = np.linalg.inv(I)
    h = -T * fraction / n

    def rhs(i, p):
        a, b1, c = inv[i] @ (p - b[i])
        x, y, z = p
        return np.array([y * c - z * b1, z * a - x * c, x * b1 - y * a])

    for i in range(2 * n, 0, -2):
        k1 = rhs(i, H)
        k2 = rhs(i - 1, H + k1 * (h / 2))
        k3 = rhs(i - 1, H + k2 * (h / 2))
        k4 = rhs(i - 2, H + k3 * h)
        H = H + (h / 6) * (k1 + 2 * k2 + 2 * k3 + k4)
    return inv[0] @ (H - b[0])


def arm_delta(degrees):
    delta = np.zeros(D)
    delta[: len(degrees)] = np.deg2rad(degrees)
    return delta


def aim_spin(
    desired, *, q0=READY, layout=REFERENCE, T=2.4, fraction=0.5, elbow=0.0, guess=(0.0, 5.0, 0.0)
):
    """Choose three shoulder excursions to brake an independently given spin."""
    full = Connection(dexterous(layout))
    core = Connection(dexterous(minus_shield(layout)))
    lo, hi = LO[:3] - q0[:3] + 0.01, HI[:3] - q0[:3] - 0.01
    x = np.deg2rad(guess)
    for n in (24, 160):

        def err(a, n=n):
            d = np.r_[a, np.deg2rad(elbow), np.zeros(D - 4)]
            return compatible_spin(full, core, q0, d, T, fraction, n) - np.deg2rad(desired)

        opt = least_squares(err, x, bounds=(lo, hi), ftol=1e-13, gtol=1e-13, xtol=1e-13, max_nfev=60)
        x = opt.x
        if np.linalg.norm(opt.fun) > 1.0e-6:
            raise ValueError(f"No solution for incoming spin {desired}")
    return np.r_[x, np.deg2rad(elbow), np.zeros(D - 4)]


def separation_track(layout, hull_states, plate_states, *, hull_xml=None):
    """Track the minimum actual distance including the former carrier link."""
    m = detached(layout, True, hull_xml=hull_xml)
    d = mj.MjData(m)
    plate = m.geom("plate").id
    ids = np.delete(np.arange(m.ngeom), plate)
    gap = []
    for a, b in zip(hull_states, plate_states, strict=True):
        d.qpos[:-7] = a
        d.qpos[-7:] = b
        mj.mj_fwdPosition(m, d)
        gap.append(min(mj.mj_geomDistance(m, d, i, plate, 1000.0, None) for i in ids))
    return np.array(gap)


@dataclass
class Handover:
    """Independent integration streams at the end of the arm sweep."""

    core: mj.MjModel
    hull: mj.MjData
    plate: mj.MjModel
    free: mj.MjData


@dataclass
class ReleaseFlight:
    stats: dict
    before: object
    after: object
    split: dict
    data: dict
    handover: Handover


def coast_hull(m, d, seconds, dt):
    """With actuators disabled, measure passive drift, spin and joint motion."""
    steps = max(1, round(seconds / dt))
    m.opt.timestep = seconds / steps
    rows = []
    for _ in range(steps):
        mj.mj_step(m, d)
        rows.append(np.r_[d.qpos, d.qvel])
    return np.array(rows)


def experiment(
    delta,
    *,
    incoming=None,
    q0=READY,
    T=2.4,
    fraction=0.5,
    steps=800,
    dwell=3.0,
    layout=REFERENCE,
    cap=CAP,
    check=True,
    radial=False,
):
    """Execute a sweep with a single split, then coast the two free bodies."""
    if not 0 < fraction < 1 or min(T, dwell) <= 0:
        raise ValueError("Bad flight timing")
    if not radial and (np.any(q0 + delta < LO) or np.any(q0 + delta > HI)):
        raise ValueError("Throw exceeds limits")
    if radial and incoming is None:
        incoming = np.zeros(3)
    motion = preload if radial else ramp
    loaded = dexterous(layout)
    core = dexterous(minus_shield(layout))
    plate = detached(layout)
    if incoming is None:
        incoming = np.rad2deg(
            compatible_spin(Connection(loaded), Connection(core), q0, delta, T, fraction)
        )
    model = spin_in(loaded, q0, np.deg2rad(incoming))
    pre = motion(np.linspace(0, fraction, 2 * steps + 1), q0, delta, T)
    a = run_phase(loaded, model, pre, T * fraction, cap)
    # No post-hoc edits to qpos or qvel at either endpoint of either phase.
    main, payload, split = release(loaded, model, core, plate)
    post = motion(np.linspace(fraction, 1, 2 * steps + 1), q0, delta, T)
    b = run_phase(core, main, post, T * (1 - fraction), cap)
    kin = inspect(core, main, split["before"]["C"])
    dt = T * (1 - fraction) / steps
    ready = Handover(core, mj.MjData(core), plate, mj.MjData(plate))
    mj.mj_copyData(ready.hull, core, main)
    tail = coast_hull(core, main, dwell, 0.01)
    poses = np.vstack([b.data["qpos"], tail[:, : core.nq]])
    vel = np.vstack([b.data["qvel"], tail[:, core.nq :]])
    t = np.r_[b.data["t"], b.data["t"][-1] + np.linspace(0, dwell, len(tail) + 1)[1:]]
    free = np.empty((len(t), 7))
    free[0] = payload.qpos
    for i in range(1, len(t)):
        plate.opt.timestep = dt if i <= steps else dwell / len(tail)
        mj.mj_step(plate, payload)
        free[i] = payload.qpos
        if i == steps:
            mj.mj_copyData(ready.free, plate, payload)
    plate_end = inspect(plate, payload, split["before"]["C"])
    hull_end = inspect(core, main, split["before"]["C"])
    miss = separation_track(layout, poses, free)
    mass = core.body_mass.sum()
    velocity = split["hull"]["P"] / mass
    p0 = loaded.body_mass.sum() * a.data["com_vel"][0]
    h0 = a.data["H"][0] + np.cross(a.data["com"][0] - split["before"]["C"], p0)
    h_error = np.linalg.norm(hull_end["H"] + plate_end["H"] - h0)
    p_error = np.linalg.norm(hull_end["P"] + plate_end["P"] - p0)
    e_error = abs(
        hull_end["K"]
        + plate_end["K"]
        - a.data["kinetic"][0]
        - a.stats["net_work_J"]
        - b.stats["net_work_J"]
    )
    residual = np.rad2deg(np.linalg.norm(b.data["qvel"][-1, 3:6]))
    dtheta = (rotation(poses[steps, 3:7]).inv() * rotation(poses[steps:, 3:7])).magnitude()
    drift = np.linalg.norm(b.data["com"] - b.data["com"][0] - velocity * b.data["t"][:, None], axis=1)
    # The shield angular momentum is resolved into spin and orbital terms.
    plate_H = split["plate"]["H"]
    stats = dict(
        initial_x_deg_s=float(incoming[0]),
        initial_y_deg_s=float(incoming[1]),
        initial_z_deg_s=float(incoming[2]),
        initial_omega_deg_s=float(np.linalg.norm(incoming)),
        initial_H_Nms=np.linalg.norm(h0),
        hull_at_split_H_Nms=np.linalg.norm(split["hull"]["spin"]),
        plate_spin_H_Nms=np.linalg.norm(split["plate"]["spin"]),
        plate_orbit_H_Nms=np.linalg.norm(plate_H - split["plate"]["spin"]),
        plate_H_Nms=np.linalg.norm(plate_H),
        hull_final_H_Nms=np.linalg.norm(kin["spin"]),
        final_omega_deg_s=residual,
        final_joint_rate_deg_s=b.stats["final_joint_rate_deg_s"],
        turn_deg=np.rad2deg(rotation(poses[steps, 3:7]).magnitude()),
        coast_drift_deg=np.rad2deg(dtheta.max()),
        flight_s=T,
        release_s=T * fraction,
        coast_s=dwell,
        shield_kg=plate.body_mass.sum(),
        remaining_kg=mass,
        drift_m_s=np.linalg.norm(velocity),
        coast_distance_m=dwell * np.linalg.norm(velocity),
        shield_speed_m_s=np.linalg.norm(payload.qvel[:3]),
        relative_speed_m_s=np.linalg.norm(payload.qvel[:3] - velocity),
        shield_spin_deg_s=np.rad2deg(np.linalg.norm(payload.qvel[3:])),
        clearance_m=miss.min(),
        final_gap_m=miss[-1],
        self_clearance_m=min(x.stats["min_clearance_m"] for x in (a, b)),
        positive_work_J=sum(x.stats["positive_work_J"] for x in (a, b)),
        propellant_kg=0.0,
        peak_torque_Nm=max(x.stats["requested_torque_Nm"] for x in (a, b)),
        peak_rate_deg_s=max(x.stats["peak_rate_deg_s"] for x in (a, b)),
        peak_power_W=max(x.stats["stage_peak_power_W"] for x in (a, b)),
        split_P_Ns=split["residual"]["P"],
        split_H_Nms=split["residual"]["H"],
        split_K_J=split["residual"]["K"],
        total_P_error_Ns=p_error,
        total_H_error_Nms=h_error,
        total_K_error_J=e_error,
        ballistic_error_m=drift.max(),
        **readiness(Connection(core), poses[steps, 7:]),
    )
    if check:
        a.validate(closed=False, stationary=False)
        b.validate(closed=False, stationary=False, inertial=False)
        if miss.min() <= 0 or max(p_error, h_error, e_error) > 1e-3 or drift.max() > 1e-5:
            raise AssertionError(
                f"Separation failed gap={miss.min()} balance={p_error, h_error, e_error}"
            )
    return ReleaseFlight(stats, a, b, split, dict(t=t, free=free, qpos=poses, qvel=vel, gap=miss), ready)


def brake_keep(delta, target, incoming, *, layout=REFERENCE, q0=READY, steps=2000):
    """Keep the shield and match the throw's measured final joints and attitude.

    Vary duration and RCS duty at fixed path, prescribing the required angular
    momentum curve. Apply point forces only. No change in linear velocity.
    """
    from .continuation import arc_for
    from .dynamics import MAX_THRUST
    from .flight import fly

    m = dexterous(layout)
    conn = Connection(m)
    k = np.tile(q0, (3, 1))
    k[2] += delta
    h0 = conn.matrices(q0[None])[0, :, :3] @ np.deg2rad(incoming)
    choices = []
    for duty in (0.15, 0.30, 0.40, 0.50):
        arc = arc_for(conn, q0, k, 240, True, duty)

        def evaluate(T, arc=arc):
            arc.incoming(h0 * T)
            a = arc.correction(target)
            e = arc.measures(a)
            return (
                max(
                    np.sqrt(e["torque"] / CAP),
                    np.sqrt(e["force"] / MAX_THRUST),
                    e["rate"] / np.deg2rad(RATE),
                )
                / T
            )

        lo, hi = 0.01, 1.0
        while evaluate(hi) > 0.992:
            hi *= 1.5
            if hi > 200.0:
                raise ValueError("No feasible thruster solution")
        for _ in range(18):
            mid = 0.5 * (lo + hi)
            if evaluate(mid) > 0.992:
                lo = mid
            else:
                hi = mid
        choices.append((hi, duty))
    T, duty = min(choices)
    arc = arc_for(conn, q0, k, 640, True, duty).incoming(h0 * T)
    a = arc.correction(target)
    plan = Segment(
        "keep",
        T,
        tuple(q0),
        tuple(k.ravel()),
        quaternion(target),
        moment=tuple(a),
        direct=True,
        duty=duty,
        spin=tuple(incoming),
    )
    return fly(plan, CAP, RATE, steps, 10.0, plant=m)
