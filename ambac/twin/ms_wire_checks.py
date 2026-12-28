"""Independent joint, actuator and line-of-sight checks on a tether trace."""

import numpy as np
from scipy.spatial.transform import Rotation

from .common import D2R, G0, ISP
from .condition import assemble
from .ms_aperture import fired
from .ms_module import CAP


def support(sim, z):
    """Compute the load on each of the six brakes in the unreduced arm tree.

    Reconstruct the rigid COM acceleration from the actual valves and guide
    loads. Use that acceleration in a separate MuJoCo inverse dynamics pass
    on the *unlocked* plant with zero joint rate and acceleration. The static
    constraint torques and instantaneous departure impulses are distinct.
    """
    M = sim.mother
    r = assemble(M.craft.name).vehicle("native")
    q = M.craft.measured
    x = r.at(q)
    np.testing.assert_allclose(x.c, M.offset, atol=1.0e-8)
    p = r.d.xanchor[1:].copy()
    axes = r.d.xaxis[1:].copy()
    if np.any(r.ancestor[:, r.usable]):
        raise ArithmeticError("Body nozzle unexpectedly attached to an arm")
    R = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True).inv().as_matrix()

    def local(v):
        return np.einsum("nij,nj->ni", R, v)

    def moment(point, force):
        return np.cross(local(point - z["com"]), force)

    forces = z["u"] @ M.nominal
    tau = z["u"] @ np.cross(M.sites, M.nominal)
    if M.drive:
        k = M.drive.ids
        u = z["u"][:, k, None]
        forces += np.sum(u * (z["gimbal"] - M.nominal[k]), axis=1)
        tau += np.sum(
            u * (np.cross(z["lip"] - M.offset, z["gimbal"]) - np.cross(M.sites[k], M.nominal[k])), axis=1
        )
    joint = np.zeros((len(R), 6))
    at_release = r.M @ z["qvel"][0]
    peak_guide = 0.0
    peak_moment = 0.0
    total_guide = 0.0
    for h in sim.hands:
        s = h.side
        J = -np.array(h.u["applied_Ns"])
        seat = z["seat_" + s]
        impulse_point = np.array(h.u.get("impulse_world_m", h.u["seat_world_m"])) - z["qpos"][0, :3]
        at_release[:3] -= J
        at_release[3:6] -= np.cross(impulse_point, J)
        j = slice(0, 3) if s == "l" else slice(3, 6)
        at_release[6:][j] -= np.sum(axes[j] * np.cross(impulse_point - p[j], J), axis=1)
        delta = z["end_" + s] - z["tip_" + s]
        pull = local(delta * (z["tension_" + s] / z["range_" + s])[:, None])
        collar = -local(z["collar_" + s])
        couple = -local(z["couple_" + s])
        guide = moment(z["tip_" + s], pull)
        total_guide = total_guide + guide
        peak_guide = max(peak_guide, float(np.linalg.norm(guide, axis=1).max()))
        mt = guide + moment(seat, collar) + couple
        peak_moment = max(peak_moment, float(np.linalg.norm(mt, axis=1).max()))
        forces += pull + collar
        tau += mt
        for k in range(j.start, j.stop):
            joint[:, k] = (mt - np.cross(p[k] - M.offset, pull + collar)) @ axes[k]
    if np.linalg.norm(at_release[:6]) > 1.0e-4:
        raise ArithmeticError(("Bad release impulse", at_release))
    w = z["qvel"][:, 3:6]
    alpha = np.linalg.solve(M.I, (tau - np.cross(w, w @ M.I.T)).T).T
    peak = 0.0
    for i in range(len(R)):
        rhs = r.at(q, omega=w[i], alpha=alpha[i], accel=forces[i] / M.mass)
        peak = max(peak, np.linalg.norm(rhs.w[3:] - tau[i]))
        joint[i] = rhs.tau - joint[i]
    if peak > 1.0e-4:
        raise ArithmeticError(("Inconsistent reduced carrier", peak))
    z["brake"] = joint
    return dict(
        reference_joints=[j.name for j in r.table],
        torque_peak_Nm=np.max(abs(joint), axis=0).tolist(),
        release_constraint_Nms=at_release[6:].tolist(),
        peak_brake_fraction=float(np.max(abs(joint) / r.effort)),
        max_unreduced_residual_Nm=float(peak),
        peak_line_moment_Nm=peak_guide,
        peak_interface_moment_Nm=peak_moment,
        peak_combined_line_Nm=float(np.linalg.norm(total_guide, axis=1).max()),
    )


def check(sim, z, result):
    c = sim.cfg
    M = sim.mother
    t = z["t"]
    r = M.r
    h0 = fired(z["u"])
    if np.any(h0 & ~M.allowed) or np.min(z["u"]) < -1.0e-7 or result["peak_jet_fraction"] > 1.000001:
        raise ArithmeticError("Invalid carrier command")
    kwargs = {}
    if M.drive:
        kwargs = {
            key: {int(j): z[label][:, i] for i, j in enumerate(M.drive.ids)}
            for key, label in (("steering", "gimbal"), ("sites", "lip"))
        }
    test = M.craft.audit(np.empty((len(t), 0)), h0, **kwargs)
    result["proxy_hits"] = test["plume"]
    result["loads"] = support(sim, z)
    result["station_ok"] = True
    result["per_valve_Ns"] = {
        name: float(f) for name, f in zip(r.names, z["u"][:-1].sum(0) * sim.dt, strict=True)
    }
    for k, h in enumerate(sim.hands):
        route = h.route
        s = h.side
        active = z["forces_" + s]
        n = z["axes_" + s]
        normal = n @ h.axis
        slope = n @ h.jet.basis.T / normal[:, :, None]
        rate = np.linalg.norm(np.diff(slope, axis=0), axis=-1) / np.diff(t)[:, None] / D2R
        angle = np.arccos(np.clip(normal, -1.0, 1.0)) / D2R
        if (
            angle.max() > c.gimbal + 1.0e-6
            or rate.max() > c.slew + 1.0e-6
            or active.max() > CAP + 1.0e-5
            or active.min() < -1.0e-7
        ):
            raise ArithmeticError("Hand actuator limit")
        if np.any(active[(t < route.start - 1.0e-6) | (t > route.end + 1.0e-6)]):
            raise ArithmeticError("Hand propulsion near the pin")
        hold = (t >= route.hold - 0.0001) & (t < route.retract - 0.0001)
        if hasattr(route, "station"):
            R = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
            local = R.inv().apply(z["pod_" + s][:, :3] - z["com"])
            xy = (local - route.arm) @ route.basis
            hold_error = np.linalg.norm(local[hold] - route.station, axis=1)
        else:
            xy = (z["pod_" + s][:, :3] - h.initial) @ h.plane
            target = h.initial + h.plane @ np.array([c.distance, c.offset])
            hold_error = np.linalg.norm(z["pod_" + s][hold, :3] - target, axis=1)
        peak = float(hold_error.max()) if hold.any() else None
        complete = bool(hold.any() and t[-1] >= route.retract - 1.0e-6 and peak <= 0.10)
        result["station_ok"] &= complete
        fire = fired(active)
        hand = result["hands"][s]
        hand.update(
            peak_angle_deg=float(angle.max()),
            peak_rate_bound_deg_s=float(rate.max()),
            peak_fraction=float(active.max() / CAP),
            mass_kg=h.mass,
            angle_margin_deg=float(c.gimbal - angle.max()),
            peak_axial_m=float(z["axial_" + s].max()),
            peak_radial_m=float(z["radial_" + s].max()),
            max_payout_m=float(z["line_" + s].max()),
            min_payout_m=float(z["line_" + s].min()),
            max_stretch_m=float(np.maximum(z["range_" + s] - z["line_" + s], 0.0).max()),
            max_slack_m=float(np.maximum(z["line_" + s] - z["range_" + s], 0.0).max()),
            max_motor_N=float(abs(z["motor_" + s]).max()),
            line_impulse_Ns=float(z["integrals"][-1, 15 + k]),
            peak_tension_N=float(z["tension_" + s].max()),
            peak_speed_m_s=float(np.linalg.norm(z["vel_" + s][:, :3], axis=1).max()),
            lit_min_range_m=float(z["axial_" + s][fire.any(1)].min()) if fire.any() else None,
            station_error_m=peak,
            station_ok=complete,
            station_mean_m=xy[hold].mean(0).tolist() if hold.any() else None,
            static_rank=h.u["rank"],
            force_component_rank=int(np.linalg.matrix_rank(h.jet.A)),
            impulse_Ns=(active[:-1].sum(0) * sim.dt).tolist(),
            propellant_kg=float(active[:-1].sum() * sim.dt / (G0 * ISP)),
        )
    np.testing.assert_allclose(
        sum(result["per_valve_Ns"].values()), z["integrals"][-1, 11], atol=1.0e-6, rtol=1.0e-9
    )
    np.testing.assert_allclose(
        sum(item["propellant_kg"] for item in result["hands"].values()),
        result["hand_fuel_kg"],
        atol=1.0e-7,
        rtol=1.0e-9,
    )
    if (
        result["loads"]["peak_brake_fraction"] > 1.0
        or max(result["peak_P_error_Ns"], result["peak_H_error_Nms"]) > 0.005
    ):
        raise ArithmeticError("Carrier brake torque or momentum audit")
    return result
