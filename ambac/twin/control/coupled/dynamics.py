"""Reduced free-flight dynamics for a tree of revolutes using COM acceleration."""

import casadi as ca
import numpy as np
from scipy.spatial.transform import Rotation


def body(rig, enabled):
    m = rig.m
    n = m.nu
    if not (
        m.nv == n + 6
        and m.nbody == n + 2
        and (m.jnt_type[1:] == 3).all()
        and np.all(m.jnt_bodyid == np.arange(1, n + 2))
        and not np.any(m.qpos0[7:])
        and not np.any(m.dof_armature)
        and not np.any(m.jnt_pos)
        and not np.any(m.body_quat[:, 1:])
    ):
        raise ValueError("Expected unmixed tree of hinges with local joint frames")
    q, v, a = [ca.SX.sym(k, n) for k in ("q", "v", "a")]
    w = ca.SX.sym("w", 3)
    u = ca.SX.sym("f", len(enabled))
    cross = ca.cross
    zero = ca.SX.zeros(3)
    I = ca.SX.eye(3)
    pos = [None, zero]
    axes = [None, None]
    rot = [None, I]
    omega = [None, w]
    accel = [None, zero]
    alpha = [None, zero]
    inertia = [None]
    com = [None]
    dcom = [None]
    gyro = [None]
    for i in range(1, m.nbody):
        if i > 1:
            b = int(m.body_parentid[i])
            j = i - 2
            l = rot[b] @ m.body_pos[i]
            k = ca.DM(m.jnt_axis[i - 1])
            K = ca.skew(k)
            rot.append(rot[b] @ (I + ca.sin(q[j]) * K + (1 - ca.cos(q[j])) * (K @ K)))
            z = rot[b] @ k
            axes.append(z)
            pos.append(pos[b] + l)
            omega.append(omega[b] + v[j] * z)
            alpha.append(alpha[b] + a[j] * z + v[j] * cross(omega[b], z))
            accel.append(accel[b] + cross(alpha[b], l) + cross(omega[b], cross(omega[b], l)))
        r = rot[i] @ m.body_ipos[i]
        R = rot[i] @ Rotation.from_quat(m.body_iquat[i], scalar_first=True).as_matrix()
        J = R @ ca.diag(ca.DM(m.body_inertia[i])) @ R.T
        inertia.append(J)
        com.append(pos[i] + r)
        dcom.append(accel[i] + cross(alpha[i], r) + cross(omega[i], cross(omega[i], r)))
        gyro.append(J @ alpha[i] + cross(omega[i], J @ omega[i]))
    bodies = range(1, m.nbody)
    mass = m.body_mass
    centroid = sum(mass[i] * com[i] for i in bodies) / rig.mass
    mean = sum(mass[i] * dcom[i] for i in bodies) / rig.mass
    force = [zero] * m.nbody
    moment = [zero] * m.nbody
    for j, id in enumerate(rig.ids[enabled]):
        b = m.site_bodyid[id]
        f = u[j] * (rot[b] @ Rotation.from_quat(m.site_quat[id], scalar_first=True).as_matrix()[:, 2])
        force[b] = force[b] + f
        moment[b] = moment[b] + cross(pos[b] + rot[b] @ m.site_pos[id] - centroid, f)
    F = sum(force)
    rhs = sum(moment)
    M = ca.SX.zeros(3, 3)
    for i in bodies:
        r = com[i] - centroid
        M += inertia[i] - mass[i] * (ca.skew(r) @ ca.skew(r))
        rhs -= gyro[i] + mass[i] * cross(r, dcom[i])
    dw = ca.inv(M) @ rhs
    for i in bodies:
        r = com[i] - centroid
        Fi = mass[i] * (dcom[i] - mean + cross(dw, r) + F / rig.mass)
        force[i] = Fi - force[i]
        moment[i] = gyro[i] + inertia[i] @ dw + cross(r, Fi) - moment[i]
    tau = ca.SX.zeros(n)
    for i in range(m.nbody - 1, 1, -1):
        b = m.body_parentid[i]
        tau[i - 2] = ca.dot(axes[i], moment[i] - cross(pos[i] - centroid, force[i]))
        moment[b] = moment[b] + moment[i]
        force[b] = force[b] + force[i]
    return ca.Function("body", [q, v, a, w, u], [dw, F / rig.mass, tau])


def fdyn(dyn, s, d):
    """World-from-hull quaternion (scalar first), body rate, COM position and velocity."""
    x = ca.SX.sym("x", 13)
    q = ca.SX.sym("q", s)
    dq = ca.SX.sym("v", s)
    a = ca.SX.sym("a", s)
    u = ca.SX.sym("u", d)
    w = x[4:7]
    alpha, acc, tau = dyn(q, dq, a, w, u)
    r = x[1:4]
    rhs = ca.vertcat(
        -0.5 * ca.dot(w, r),
        0.5 * (x[0] * w + ca.cross(r, w)),
        alpha,
        x[10:13],
        acc + 2 * ca.cross(r, x[0] * acc + ca.cross(r, acc)),
    )
    return ca.Function("ode", [x, q, dq, a, u], [rhs, tau])
