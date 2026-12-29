"""MuJoCo forward rollout, synchronized telemetry and conservation checks."""

from dataclasses import dataclass
from itertools import combinations
from threading import RLock

import mujoco as mj
import numpy as np

from .dynamics import G0, ISP, MAX_GIMBAL, MAX_RATE, Controller, Plan

_CALLBACK_LOCK = RLock()  # mjcb_control is global. Use processes for parallel runs.


def _norm(x):
    return np.linalg.norm(x, axis=-1)


@dataclass
class Run:
    plan: Plan
    data: dict[str, np.ndarray]
    stats: dict

    def validate(self, target=None, *, closed=True, stationary=True, inertial=True, tracking_tol=1e-3):
        """Reject saturation, nonclosing trajectories and conservation failures."""
        s = self.stats
        bounds = {
            "requested_torque_Nm": s["torque_cap_Nm"] * (1 + 1e-8),
            "peak_torque_Nm": s["torque_cap_Nm"] * (1 + 1e-8),
            "peak_rate_deg_s": s["rate_cap_deg_s"] * (1 + 1e-6),
            "peak_gimbal_deg": np.rad2deg(MAX_GIMBAL) + 1e-5,
            "tracking_error_deg": tracking_tol,
            "momentum_rel": 2e-6,
            "linear_impulse_rel": 2e-6,
            "energy_rel": 2e-5,
            "joint_limit_overrun_deg": 1e-5,
        }
        if "peak_utilization" in s:
            bounds["peak_utilization"] = 1 + 1e-8
        if target is not None:
            bounds["yaw_error"] = 1e-3
        if closed:
            bounds["joint_closure_deg"] = 1e-3
        if stationary:
            bounds.update(final_omega_deg_s=0.001, final_joint_rate_deg_s=0.001)
        if inertial:
            bounds["max_com_drift_m"] = 1e-4
        values = {**s, "yaw_error": abs(s["yaw_deg"] - (target or 0))}
        issues = {k: (values[k], cap) for k, cap in bounds.items() if not 0 <= values[k] <= cap}
        if s["min_clearance_m"] is not None and s["min_clearance_m"] <= 0:
            issues["clearance_m"] = (s["min_clearance_m"], 0)
        if issues:
            raise AssertionError(f"{self.plan.name}: failed checks (actual, limit) = {issues}")
        return self


def shell_pairs(m):
    """Pairs for planning and verification. Includes adjacent link shells, excluding only
    the mounting balls against their parent sockets. The three benchmark
    models use the coarser non-adjacent link test.
    """
    pairs = []
    for i, j in combinations(range(m.ngeom), 2):
        left, right = m.geom_bodyid[i], m.geom_bodyid[j]
        if left == right:
            continue
        if m.body_parentid[right] == left and (m.nu not in (12, 16, 20) or m.geom_group[j] == 2):
            continue
        pairs.append((i, j))
    return pairs


def clearance(m, positions, cycles, *, samples=None, witness=False):
    """Nearest signed cross-link clearance on the specified sample grid."""
    pairs = shell_pairs(m)
    if not pairs:
        return None
    d = mj.MjData(m)
    left, right = np.asarray(pairs).T
    radii = m.geom_rbound[left] + m.geom_rbound[right]
    nearest = 100.0
    contact = None
    # Use conservative bounding spheres before the convex distance queries.
    # The articulated model is checked at every recorded integration step.
    count = samples or (len(positions) if m.nu in (12, 16, 20) else cycles * 320 + 1)
    for i in np.linspace(0, len(positions) - 1, count, dtype=int):
        d.qpos[:] = positions[i]
        mj.mj_fwdPosition(m, d)
        delta = d.geom_xpos[left] - d.geom_xpos[right]
        dist2 = np.einsum("ij,ij->i", delta, delta)
        for k in np.flatnonzero(dist2 <= (radii + max(nearest, 0.0)) ** 2):
            a, b = pairs[k]
            value = mj.mj_geomDistance(m, d, a, b, max(nearest, 1.0e-6), None)
            if value < nearest:
                nearest = value
                contact = (int(i), a, b)
    return (nearest, contact) if witness else nearest


def initial_data(m, plan):
    d = mj.MjData(m)
    if plan.motion == "spatial":
        d.qpos[3:7] = plan.start
        if hasattr(plan, "q0"):
            d.qpos[7:] = plan.q0
        if any(plan.spin):
            # Rotate about the system COM initially, not about the base joint.
            mj.mj_fwdKinematics(m, d)
            d.qvel[3:6] = np.deg2rad(plan.spin)
            root = m.body("trunk").id
            omega_world = d.xmat[root].reshape(3, 3) @ d.qvel[3:6]
            d.qvel[:3] = -np.cross(omega_world, d.subtree_com[root] - d.qpos[:3])
    return d


def simulate(m, plan, rate_limit=MAX_RATE, *, controller=None, state=None, execution=None):
    """Integrate a free base with limited joint motors and physical jet forces."""
    dt = m.opt.timestep
    n = round(plan.duration / dt)
    if n < 4 or abs(n * dt - plan.duration) > 1e-8:
        raise ValueError("Duration must span an integer number of timesteps")
    if m.opt.integrator != mj.mjtIntegrator.mjINT_RK4:
        raise ValueError("Controller requires RK4")
    d = initial_data(m, plan) if state is None else state
    control = controller if controller is not None else Controller(m, plan, n)
    # A handover may change dt after the control object was constructed.
    control.weights = np.array([1, 2, 2, 1]) * dt / 6
    control.time0 = d.time
    jets = control.jets
    root = m.body("trunk").id
    tip = m.site("tool" if plan.motion in ("platform", "wheel") else "wrist_l").id
    size = dict(
        qpos=m.nq,
        qvel=m.nv,
        tau=m.nu,
        com=3,
        com_vel=3,
        H=3,
        jet_position=3 * len(jets.sites),
        jet_force=3 * len(jets.sites),
        integral=10,
        tip=3,
        base_acc=3,
    )
    a = {k: np.empty((n + 1, dim)) for k, dim in size.items()}
    a["kinetic"] = np.empty(n + 1)
    a["gimbal"] = np.zeros(n + 1)
    a["body_pos"] = np.empty((n + 1, m.nbody - 1, 3))
    a["body_quat"] = np.empty((n + 1, m.nbody - 1, 4))
    a["t"] = np.arange(n + 1) * dt
    mass = float(m.body_mass.sum())
    with _CALLBACK_LOCK:
        previous = mj.get_mjcb_control()
        mj.set_mjcb_control(control)
        try:
            for i in range(n + 1):
                control.step = i
                control.stage = None
                if execution is not None:
                    if i == n:
                        execution.cutoff(d)
                        # Endpoint torque in the original dataset is a readout.
                        # Recompute it on a copy, never on the released body.
                        snapshot = mj.MjData(m)
                        mj.mj_copyData(snapshot, m, d)
                        d = snapshot
                    else:
                        execution.dispatch(m, d, control, i)
                # mj_step leaves derived quantities at an intermediate state.
                # Recompute them at the *recorded* positions and velocities.
                mj.mj_forward(m, d)
                mj.mj_subtreeVel(m, d)
                a["qpos"][i], a["qvel"][i] = d.qpos, d.qvel
                a["tau"][i] = d.actuator_force
                a["com"][i], a["com_vel"][i] = d.subtree_com[root], d.subtree_linvel[root]
                a["H"][i] = d.subtree_angmom[root]
                a["body_pos"][i], a["body_quat"][i] = d.xpos[1:], d.xquat[1:]
                a["jet_position"][i] = d.site_xpos[jets.sites].ravel()
                a["jet_force"][i] = jets.forces.ravel()
                a["integral"][i] = control.integrals
                a["kinetic"][i] = 0.5 * d.qvel @ control.mass @ d.qvel
                a["base_acc"][i] = d.qacc[:3]
                a["tip"][i] = d.site_xpos[tip]
                if plan.mount == "pods":
                    a["gimbal"][i] = jets.gimbal
                if plan.mount == "wrist":
                    f = jets.forces[0]
                    mag = np.linalg.norm(f)
                    if mag:
                        cosine = abs(f @ d.site_xmat[jets.sites[0], ::3]) / mag
                        a["gimbal"][i] = np.arccos(min(1, cosine))
                if i == n:
                    break
                control.stage = 0
                mj.mj_step(m, d)
                if control.stage != 4 or d.time - control.time0 < (i + 0.5) * dt:
                    raise RuntimeError("Unexpected RK4 callback sequence or state reset")
        finally:
            mj.set_mjcb_control(previous)
    if np.any(d.warning.number):
        raise AssertionError(f"MuJoCo warning counts {d.warning.number}")
    if not all(np.isfinite(x).all() for x in a.values()):
        raise FloatingPointError("Non-finite simulation data")

    q, v, integ = a["qpos"], a["qvel"], a["integral"]
    w, x, y, z = q[:, 3:7].T
    a["yaw"] = np.rad2deg(np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))))
    a["pitch"] = np.rad2deg(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    a["roll"] = np.rad2deg(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    a["fuel"] = integ[:, 6] / (G0 * ISP)
    a["H_error"] = _norm(a["H"] - a["H"][0] - integ[:, 3:6])
    a["P_error"] = _norm(mass * (a["com_vel"] - a["com_vel"][0]) - integ[:, :3])
    a["energy_error"] = np.abs(a["kinetic"] - a["kinetic"][0] - integ[:, 7] - integ[:, 8])
    a["drift"] = _norm(a["com"] - a["com"][0])
    a["power"] = np.maximum(0, a["tau"] * v[:, 6:]).sum(axis=1)
    a["tip_speed"] = _norm(np.gradient(a["tip"], dt, axis=0, edge_order=2))
    a["tip_acc"] = np.pad(_norm(np.diff(a["tip"], n=2, axis=0) / dt**2), 1, mode="edge")
    # Spin of the trunk plus orbital momentum of its inertial center about
    # the system COM. The remainder is carried by the moving links.
    from scipy.spatial.transform import Rotation

    rot = Rotation.from_quat(q[:, [4, 5, 6, 3]])
    off = np.broadcast_to(m.body_ipos[root], (n + 1, 3))
    trunk_r = q[:, :3] + rot.apply(off) - a["com"]
    trunk_v = v[:, :3] + rot.apply(np.cross(v[:, 3:6], off)) - a["com_vel"]
    # A loaded hull can have principal axes tilted relative to its body frame.
    axes = Rotation.from_quat(m.body_iquat[root], scalar_first=True)
    spin = axes.apply(m.body_inertia[root] * axes.inv().apply(v[:, 3:6]))
    a["H_trunk"] = rot.apply(spin) + m.body_mass[root] * np.cross(trunk_r, trunk_v)
    a["H_links"] = a["H"] - a["H_trunk"]
    # Scale the numerical residuals by characteristic internal exchanges.
    size_m = 10.0
    speed = max(
        float(a["tip_speed"].max()),
        float(_norm(v[:, 3:6]).max()) * size_m,
        float(_norm(a["com_vel"]).max()),
    )
    p_scale = max(1, mass * speed)
    h_scale = max(1, float(_norm(a["H"]).max()), mass * size_m * speed / 10)
    limits = m.jnt_range[1:].copy()
    limits[~m.jnt_limited[1:].astype(bool)] = [-np.inf, np.inf]
    overrun = max(0.0, np.max(limits[:, 0] - q[:, 7:]), np.max(q[:, 7:] - limits[:, 1]))
    stats = dict(
        name=plan.name,
        duration_s=plan.duration,
        dt_s=dt,
        mass_kg=mass,
        torque_cap_Nm=float(np.max(control.limits)),
        rate_cap_deg_s=np.rad2deg(rate_limit),
        yaw_deg=a["yaw"][-1],
        pitch_deg=a["pitch"][-1],
        roll_deg=a["roll"][-1],
        yaw_min_deg=a["yaw"].min(),
        yaw_max_deg=a["yaw"].max(),
        final_omega_deg_s=np.rad2deg(_norm(v[-1, 3:6])),
        peak_omega_deg_s=np.rad2deg(_norm(v[:, 3:6]).max()),
        final_joint_rate_deg_s=np.rad2deg(np.max(np.abs(v[-1, 6:]))),
        joint_closure_deg=np.rad2deg(np.max(np.abs(q[-1, 7:] - q[0, 7:]))),
        tracking_error_deg=np.rad2deg(np.max(np.abs(q[:, 7:] - control.path[0, ::2]))),
        joint_limit_overrun_deg=np.rad2deg(overrun),
        peak_rate_deg_s=np.rad2deg(np.max(np.abs(v[:, 6:]))),
        peak_torque_Nm=np.max(np.abs(a["tau"])),
        requested_torque_Nm=control.peak_request.max(),
        peak_gimbal_deg=np.rad2deg(a["gimbal"].max()),
        positive_work_J=integ[-1, 9],
        net_work_J=integ[-1, 8],
        jet_work_J=integ[-1, 7],
        peak_power_W=a["power"].max(),
        stage_peak_power_W=max(a["power"].max(), control.peak_positive_power),
        peak_kinetic_J=a["kinetic"].max(),
        impulse_Ns=integ[-1, 6],
        propellant_kg=a["fuel"][-1],
        min_clearance_m=clearance(m, q, plan.cycles),
        peak_trunk_H_Nms=_norm(a["H_trunk"]).max(),
        peak_H_Nms=_norm(a["H"]).max(),
        H_error_Nms=a["H_error"].max(),
        P_error_Ns=a["P_error"].max(),
        energy_error_J=a["energy_error"].max(),
        momentum_rel=a["H_error"].max() / h_scale,
        linear_impulse_rel=a["P_error"].max() / p_scale,
        energy_rel=a["energy_error"].max() / max(1, a["kinetic"].max(), integ[-1, 9]),
        max_com_drift_m=a["drift"].max(),
        final_com_speed_m_s=_norm(a["com_vel"][-1]),
        peak_tip_speed_m_s=a["tip_speed"].max(),
        peak_tip_acc_g=a["tip_acc"].max() / G0,
        peak_root_acc_g=_norm(a["base_acc"]).max() / G0,
    )
    if np.ptp(control.limits) > 0:
        # Peak demand includes every RK substage, even if clipped by a motor.
        load = control.peak_request / control.limits
        stats.update(
            peak_utilization=float(load.max()), limiting_motor=m.actuator(int(load.argmax())).name
        )
    return Run(plan, a, stats)
