"""Latch a soft-captured pair without discarding momentum or resetting rates."""

from copy import deepcopy

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .common import D2R
from .controller import Request, Snapshot, record_state
from .ms_reel import cross


def latch(sim, z, *, coast_s=2.0):
    """Ideal internal lock after the guide has removed relative velocity.

    Use total system COM, total P and H about the *fixed* world origin.
    The assembled inertia is recomputed from the original MuJoCo plant.
    Account for projecting the remaining microscopic closure error, then
    coast unpowered with every arm joint still latched. Finally return an
    independently round-tripped state with all six bearings released.
    """
    if sim.reason != "ready" or not all(
        h.ready(s) for h, s in zip(sim.hands, sim.sensors(), strict=True)
    ):
        raise ValueError("Mechanical capture conditions have not been met")
    if not np.isfinite(coast_s) or coast_s < 0:
        raise ValueError("Invalid coast interval")
    norm = np.linalg.norm
    state = deepcopy(sim.change["initial"])
    M = sim.mother
    if M.drive:
        state["nozzle_axes"] = M.drive.export(z["gimbal"][-1])
        if M.drive.deploy:
            state["rear_deploy"] = True
    state["ports"].update(dict.fromkeys(sim.cfg.disabled, 0.0))
    state["attitude_wxyz"] = z["qpos"][-1, 3:7].tolist()
    req = Request.parse(dict(state=state), online=True)
    craft = req.craft
    rig = craft.vehicle("native")
    rig.at(craft.q)
    mass = rig.mass
    mass_error = abs(mass - sum(b.mass for b in sim.bodies))
    if mass_error > 1e-6:
        raise ArithmeticError("Reassembly mass changed")
    centre = M.mass * z["com"][-1]
    for h in sim.hands:
        centre += h.mass * z["pod_" + h.side][-1, :3]
    centre /= mass
    P = z["P"][-1]
    H = z["H"][-1]
    I = rig.M[3:, 3:] - rig.M[3:, :3] @ np.linalg.solve(rig.M[:3, :3], rig.M[:3, 3:])
    omega = np.linalg.solve(I, req.attitude.inv().apply(H - cross(centre, P)))
    state.update(
        com_m=centre.tolist(), velocity_m_s=(P / mass).tolist(), omega_body_deg_s=(omega / D2R).tolist()
    )
    req = Request.parse(dict(state=state), online=True)
    lock = Snapshot.start(req, rig)
    # rig.at(q) evaluates the mass matrix at the identity base. At a
    # moving rendezvous the base velocity is in world axes but omega is in
    # body axes. Compare at the COM, then check the full oriented model.
    energy = 0.5 * (mass * (lock.v @ lock.v) + lock.w @ I @ lock.w)
    probe = mj.MjData(rig.m)
    lock.load(rig.m, probe)
    mj.mj_fwdPosition(rig.m, probe)
    mj.mj_fwdVelocity(rig.m, probe)
    mj.mj_energyVel(rig.m, probe)
    np.testing.assert_allclose(energy, probe.energy[1], rtol=1.0e-12, atol=1.0e-8)
    # A micro-position closure changes the rotational energy at fixed P,H.
    # Separate this signed work from the always dissipative velocity lock.
    current_I = np.zeros((3, 3))
    for b in sim.bodies:
        if b is M:
            point, quat = z["com"][-1], z["qpos"][-1, 3:7]
        else:
            pose = z["pod_" + b.side][-1]
            point, quat = pose[:3], pose[3:7]
        R = Rotation.from_quat(quat, scalar_first=True).as_matrix()
        r = point - centre
        current_I += R @ b.I @ R.T + b.mass * ((r @ r) * np.eye(3) - np.outer(r, r))
    spin = H - cross(centre, P)
    rigid = 0.5 * ((P @ P) / mass + spin @ np.linalg.solve(current_I, spin))
    loss = float(z["energy"][-1] - rigid)
    work = float(energy - rigid)
    # Verify both endpoint bodies of every closed interface, not just
    # the system COM (which is deliberately continuous by construction).
    gap = float(norm(lock.pos[:3] - z["qpos"][-1, :3]))
    vmax = float(norm(lock.vel[:3] - z["qvel"][-1, :3]))
    for h in sim.hands:
        arm = h.initial - z["qpos"][0, :3]
        new_com = lock.pos[:3] + lock.R.apply(arm)
        new_velocity = lock.vel[:3] + lock.R.apply(cross(lock.w, arm))
        gap = max(gap, float(norm(new_com - z["pod_" + h.side][-1, :3])))
        vmax = max(vmax, float(norm(new_velocity - z["vel_" + h.side][-1, :3])))
    if gap > 3.0e-5 or vmax > 8.0e-5 or not -1.0e-8 <= loss <= 0.001 or abs(work) > 0.001:
        raise ArithmeticError(("Large projection at closure", gap, vmax, loss, work))
    m, d = rig.m, rig.d
    if m.nv != 6 or m.nu or m.opt.gravity.any():
        raise ArithmeticError("Expected an unpowered free rigid body")
    d = mj.MjData(m)
    m.opt.timestep = sim.dt
    m.opt.integrator = mj.mjtIntegrator.mjINT_RK4
    lock.load(m, d)
    n = round(coast_s / sim.dt)
    trace = dict(t=np.arange(n + 1) * sim.dt, qpos=np.empty((n + 1, 7)), qvel=np.empty((n + 1, 6)))
    for i in range(n + 1):
        trace["qpos"][i] = d.qpos
        trace["qvel"][i] = d.qvel
        if i < n:
            mj.mj_step(m, d)
    if d.warning.number.any():
        raise ArithmeticError("Coast integration warning")
    stop = record_state(craft, trace, n)
    for j in stop["joints"].values():
        if j["state"] != "locked" or j["rate_deg_s"] != 0:
            raise ArithmeticError("Latch moved")
        j["state"] = "active"
    for key in ("nozzle_axes", "rear_deploy"):
        if key in state:
            stop[key] = state[key]
    job = dict(state=stop, options=dict(supply="native", self_contact="allow"))
    resume = Request.parse(job, online=True)
    new = Snapshot.start(resume, resume.craft.vehicle("native"))
    np.testing.assert_allclose(np.r_[new.pos[:7], new.vel[:6]], np.r_[d.qpos, d.qvel], atol=1e-9, rtol=0)
    errors = {}
    for label, snapshot in (("lock", lock), ("coast", new)):
        errors[label + "_P_error_Ns"] = float(norm(snapshot.v * mass - P))
        errors[label + "_H_error_Nms"] = float(
            norm(snapshot.H + cross(snapshot.com, mass * snapshot.v) - H)
        )
    if max(errors.values()) > 1e-5:
        raise ArithmeticError(("Inconsistent latch", errors))
    trace["qpos"] = np.column_stack((trace["qpos"], np.tile(new.q, (n + 1, 1))))
    trace["qvel"] = np.column_stack((trace["qvel"], np.tile(new.dq, (n + 1, 1))))
    return dict(
        mass_kg=mass,
        mass_error_kg=mass_error,
        coast_s=float(trace["t"][-1]),
        at_lock=state,
        after_unlock=job,
        projection_m=gap,
        velocity_change_m_s=vmax,
        unrecovered_J=loss,
        projection_work_J=work,
        energy_before_J=float(z["energy"][-1]),
        energy_after_J=float(energy),
        post_coast_speed_m_s=float(norm(new.v)),
        post_coast_omega_deg_s=float(norm(new.w) / D2R),
        post_coast_angle_deg=float(new.R.magnitude() / D2R),
        **errors,
    ), trace
