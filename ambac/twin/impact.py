"""State jump for a moving free-base multibody plant.

Order at one time instant: release links without a separation kick, apply
the specified external impulse, then engage ideal inelastic latches. The
remaining body is never recentered on the original centre of mass.
"""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .common import D2R
from .condition import assemble, checked, descendants, limb_roots, number, template
from .controller import Request, Snapshot, vector


def observe(craft, pos, vel):
    """Velocity, momentum and inertia in the same free joint convention as MuJoCo."""
    m = craft.plant.model
    d = mj.MjData(m)
    d.qpos[:] = pos
    d.qvel[:] = vel
    mj.mj_fwdPosition(m, d)
    mj.mj_fwdVelocity(m, d)
    mj.mj_subtreeVel(m, d)
    M = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, M)
    x = Snapshot(
        pos.copy(),
        vel.copy(),
        d.subtree_com[1].copy(),
        d.subtree_linvel[1].copy(),
        d.subtree_angmom[1].copy(),
    )
    return x, d, M


def subset(craft, data, bodies, origin):
    """Independent sum of the released bodies' momenta about a common origin."""
    m = craft.plant.model
    jp = np.empty((3, m.nv))
    jw = np.empty_like(jp)
    P = np.zeros(3)
    H = np.zeros(3)
    mass = energy = 0.0
    for link in sorted(bodies):
        i = m.body(link).id
        mj.mj_jacBodyCom(m, data, jp, jw, i)
        v = jp @ data.qvel
        w = jw @ data.qvel
        frame = data.ximat[i].reshape(3, 3)
        inertia = frame @ np.diag(m.body_inertia[i]) @ frame.T
        p = m.body_mass[i] * v
        h = inertia @ w
        P += p
        H += h + np.cross(data.xipos[i] - origin, p)
        energy += 0.5 * (v @ p + w @ h)
        mass += m.body_mass[i]
    return P, H, float(mass), float(energy)


def selections(craft, labels, *, detach):
    source = template(craft.name)
    roots = limb_roots(source)
    if not isinstance(labels, list) or any(not isinstance(k, str) for k in labels):
        raise ValueError("missing and locked must be lists of joint or limb names")
    out = set()
    for name in labels:
        if name in roots:
            out.update(descendants(source, roots[name]))
        elif name in craft.joints:
            out.update(descendants(source, name) if detach else [name])
        else:
            raise ValueError(f"Unknown joint or limb: {name}")
    return out


def common_indices(before, after):
    """Columns of the tangent embedding with all newly fixed coordinates omitted."""
    idx = {j.name: i for i, j in enumerate(before.table)}
    return np.array(list(range(6)) + [6 + idx[j.name] for j in after.table])


def shield_state(craft, d, origin):
    """Subtract only the plate. Its mount stays on the moving left arm."""
    m = craft.plant.model
    mass = craft.left_shield_kg
    g = m.geom("shield").id
    half = m.geom_size[g]
    I = mass * (half @ half - half**2) / 3.0
    position = d.geom_xpos[g]
    frame = d.geom_xmat[g].reshape(3, 3)

    # Evaluate the material-point Jacobian, independently of payload.split.
    jp, jw = np.empty((2, 3, m.nv))
    mj.mj_jac(m, d, jp, jw, position, m.geom_bodyid[g])
    v = jp @ d.qvel
    w = frame.T @ (jw @ d.qvel)
    P = mass * v
    H = np.cross(position - origin, P) + frame @ (I * w)
    return dict(
        mass_kg=mass,
        size_m=(2 * half).tolist(),
        com_m=position.tolist(),
        attitude_wxyz=Rotation.from_matrix(frame).as_quat(scalar_first=True).tolist(),
        velocity_m_s=v.tolist(),
        omega_body_deg_s=(w / D2R).tolist(),
        P_Ns=P.tolist(),
        H_Nms=H.tolist(),
        energy_J=float(0.5 * (P @ v + w @ (I * w))),
    )


def event(state, change):
    """Return a new public state and an independently checked impulse budget.

    A limb label acts on its entire branch. A joint name in 'locked' latches
    just that hinge. A joint name in 'missing' releases its descendants too.
    Impulse components are in world axes, the point is in its link's axes.
    """
    checked(change, ("missing", "locked", "passive", "ports", "impulse", "release_shield"), "event")
    release = change.get("release_shield", False)
    if type(release) is not bool:
        raise ValueError("release_shield must be a boolean")
    req = Request.parse(dict(state=state, options=dict(self_contact="allow", emergency=True)))
    c = req.craft
    drop = selections(c, change.get("missing", []), detach=True)
    latch = selections(c, change.get("locked", []), detach=False)
    free = selections(c, change.get("passive", []), detach=False)
    if free & (drop | latch) or any(c.joints[k]["state"] in ("locked", "missing") for k in free):
        raise ValueError("Disconnected motor needs an existing unlocked hinge")
    if drop & latch:
        raise ValueError("Cannot latch a removed limb")
    if any(c.joints[k]["state"] == "missing" for k in latch):
        raise ValueError("Missing hinge cannot be latched")
    jet = {p.name: p for p in c.plant.ports}
    capacities = c.fractions.copy()
    for k, v in checked(change.get("ports", {}), jet, "event.ports").items():
        capacities[k] = number(v, k, 0, capacities.get(k, 1.0))
    # All velocities here are in the inertial frame, never a cruise frame.
    before = Snapshot.start(req, c.vehicle())
    x, data, M = observe(c, before.pos, before.vel)
    origin = x.com
    joints = {k: v.copy() for k, v in c.joints.items()}
    for k in drop:
        joints[k] = dict(state="missing")
    for k in free:
        joints[k].update(state="passive", effort_scale=0.0)
    detached = {j.link for j in template(c.name).joints if j.name in drop} - c.absent
    for k, p in jet.items():
        if p.link in detached:
            capacities[k] = 0.0
    released_P, released_H, mass, energy = subset(c, data, detached, origin)
    # The payload belongs to the forearm. Its lost mass and momenta are
    # already accounted for by subset() if the forearm separates.
    hand = None if "fore_r" in detached else c.right_hand
    plate = None if "fore_l" in detached else c.left_shield_kg
    if release:
        if not plate:
            raise ValueError("Releasing a shield requires a retained left forearm and attached shield")
        shield = shield_state(c, data, origin)
        released_P += shield["P_Ns"]
        released_H += shield["H_Nms"]
        mass += plate
        energy += shield["energy_J"]
        plate = None
    survivor = assemble(
        c.name,
        joints=joints,
        ports=capacities,
        right_hand=hand,
        left_shield_kg=plate,
        physical=True,
        emergency=True,
    )
    keep = common_indices(c, survivor)
    pos = np.r_[x.pos[:7], survivor.q]
    pre, d, A = observe(survivor, pos, x.vel[keep])
    energy_whole = float(0.5 * x.vel @ M @ x.vel)
    energy_survivor = float(0.5 * pre.vel @ A @ pre.vel)
    lost_balance = abs(energy_whole - energy - energy_survivor)
    if abs(c.plant.gross - mass - survivor.plant.gross) > 1e-6 or lost_balance > 1e-5:
        raise ArithmeticError("Released body mass or kinetic energy imbalance")
    hit = checked(
        change.get("impulse", {}), ("link", "point_local_m", "linear_Ns", "angular_Nms"), "impulse"
    )
    link = hit.get("link", "hull")
    if not isinstance(link, str) or link not in survivor.plant.blocks:
        raise ValueError("Impulse link is absent")
    m = survivor.plant.model
    i = m.body(link).id
    point = d.xpos[i] + d.xmat[i].reshape(3, 3) @ vector(
        hit.get("point_local_m", [0] * 3), 3, "point_local_m"
    )
    impulse = vector(hit.get("linear_Ns", [0] * 3), 3, "linear_Ns")
    couple = vector(hit.get("angular_Nms", [0] * 3), 3, "angular_Nms")
    generalized = np.zeros(m.nv)
    mj.mj_applyFT(m, d, impulse, couple, point, i, generalized)
    kicked = pre.vel + np.linalg.solve(A, generalized)
    work = float(0.5 * (pre.vel + kicked) @ generalized)
    for k in latch:
        joints[k].pop("damping_Nm_s", None)
        joints[k].update(state="locked", rate_deg_s=0.0)
    post = assemble(
        c.name,
        joints=joints,
        ports=capacities,
        right_hand=hand,
        left_shield_kg=plate,
        physical=True,
        emergency=True,
    )
    axes = common_indices(survivor, post)
    qpos = np.r_[x.pos[:7], post.q]
    # Perfectly plastic latch: preserve momentum along every free generalized
    # coordinate, not just along the hull axes. Constraint impulses do no work
    # in admissible virtual displacements. Lost kinetic energy becomes heat.
    active = A[np.ix_(axes, axes)]
    vel = np.linalg.solve(active, (A @ kicked)[axes]) if latch else kicked
    y, _, B = observe(post, qpos, vel)
    if not np.allclose(active, B, rtol=1e-8, atol=1e-5):
        raise ArithmeticError("Inertia of latched model does not match tangent projection")
    kinetic = float(0.5 * vel @ B @ vel)
    dissipated = float(0.5 * kicked @ A @ kicked - kinetic)
    generalized_misfit = float(np.max(abs((A @ kicked)[axes] - B @ vel)))
    P = post.plant.gross * y.v
    H = y.H + np.cross(y.com - origin, P)
    p_error = float(np.linalg.norm(P + released_P - c.plant.gross * x.v - impulse))
    h_error = float(np.linalg.norm(H + released_H - x.H - couple - np.cross(point - origin, impulse)))
    e_error = abs(kinetic + energy + dissipated - energy_whole - work)
    if min(dissipated, energy) < -1.0e-5 or max(p_error, h_error, e_error, generalized_misfit) > 1.0e-4:
        raise ArithmeticError(
            f"Impact balance failure {p_error, h_error, e_error, generalized_misfit, dissipated}"
        )
    state_out = dict(
        **post.snapshot(y.q, y.dq),
        **({"nozzle_axes": req.nozzle_axes.copy()} if req.nozzle_axes is not None else {}),
        **({"rear_deploy": True} if req.rear_deploy else {}),
        **({"plume_used": req.plume_used.copy()} if req.plume_used is not None else {}),
        attitude_wxyz=y.R.as_quat(scalar_first=True).tolist(),
        omega_body_deg_s=(y.w / D2R).tolist(),
        com_m=y.com.tolist(),
        velocity_m_s=y.v.tolist(),
    )
    exceeded = [j.name for j, s in zip(post.table, y.dq, strict=True) if abs(s) > j.speed + 1e-9]
    return dict(
        state=state_out,
        event=change,
        starting_state=req.export()["state"],
        **({"shield": shield} if release else {}),
        dropped_links=sorted(detached),
        latched_joints=sorted(latch),
        disconnected_joints=sorted(free),
        before_kg=c.plant.gross,
        after_kg=post.plant.gross,
        detached_kg=mass,
        inertial_reference_m=origin.tolist(),
        point_world_m=point.tolist(),
        before_H_Nms=x.H.tolist(),
        after_H_about_own_com_Nms=y.H.tolist(),
        before_P_Ns=(c.plant.gross * x.v).tolist(),
        after_P_Ns=P.tolist(),
        detached_H_Nms=released_H.tolist(),
        detached_P_Ns=released_P.tolist(),
        com_jump_m=(y.com - x.com).tolist(),
        base_velocity_change=(vel[:6] - x.vel[:6]).tolist(),
        before_energy_J=energy_whole,
        after_energy_J=kinetic,
        released_energy_J=energy,
        impulse_work_J=work,
        latch_loss_J=max(0.0, dissipated),
        P_error_Ns=p_error,
        H_error_Nms=h_error,
        energy_error_J=float(e_error),
        constraint_error=generalized_misfit,
        out_of_range_rates=exceeded,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="A request containing state or an exported snapshot")
    parser.add_argument("change", type=Path, help="JSON description of a single instantaneous event")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    data = json.loads(args.input.read_text())
    result = event(data.get("state", data), json.loads(args.change.read_text()))
    args.output.mkdir(exist_ok=True, parents=True)
    write(args.output / "event.json", result)
    write(args.output / "state.json", result["state"])
    options = dict(data.get("options", {}))
    options.setdefault("self_contact", "allow")
    if result["out_of_range_rates"]:
        options.setdefault("emergency", True)
    write(
        args.output / "request.json",
        dict(state=result["state"], goal=data.get("goal", {}), options=options),
    )
    print(
        json.dumps({k: v for k, v in result.items() if k not in ("starting_state", "state")}, indent=2)
    )


if __name__ == "__main__":
    main()
