"""Angular momentum in a body basis for a free revolute tree and three wheels."""

import casadi as ca
import numpy as np
from scipy.spatial.transform import Rotation


def connection(assembly):
    """Return locked tensor I(q) and internal angular momentum A(q)v."""
    m = assembly.original.m
    if (
        m.nbody != m.nu + 2
        or np.any(m.jnt_type[1:] != 3)
        or np.any(m.jnt_pos)
        or np.any(m.body_quat[:, 1:])
        or np.any(m.dof_armature)
        or np.any(m.qpos0[7:])
    ):
        raise ValueError("Expected the five revolute test fixtures")
    q = ca.SX.sym("q", m.nu)
    v = ca.SX.sym("v", m.nu + 3)
    Z, I = ca.SX.zeros(3), ca.SX.eye(3)
    R, p, u, w = [None, I], [None, Z], [None, Z], [None, Z]
    x, dx, J = [None], [None], [None]
    for i in range(1, m.nbody):
        if i > 1:
            b = int(m.body_parentid[i])
            z = ca.DM(m.jnt_axis[i - 1])
            S = ca.skew(z)
            d = R[b] @ m.body_pos[i]
            p.append(p[b] + d)
            u.append(u[b] + ca.cross(w[b], d))
            w.append(w[b] + R[b] @ z * v[i - 2])
            R.append(R[b] @ (I + ca.sin(q[i - 2]) * S + (1 - ca.cos(q[i - 2])) * (S @ S)))
        y = R[i] @ m.body_ipos[i]
        x.append(p[i] + y)
        dx.append(u[i] + ca.cross(w[i], y))
        U = R[i] @ Rotation.from_quat(m.body_iquat[i], scalar_first=True).as_matrix()
        J.append(U @ ca.diag(ca.DM(m.body_inertia[i])) @ U.T)
    bodies = range(1, m.nbody)
    center = sum(m.body_mass[i] * x[i] for i in bodies) / assembly.rig.mass
    r = [None] + [x[i] - center for i in bodies]
    L = sum(J[i] - m.body_mass[i] * ca.mtimes([ca.skew(r[i])] * 2) for i in bodies)
    h = sum(J[i] @ w[i] + m.body_mass[i] * ca.cross(r[i], dx[i]) for i in bodies)
    h += assembly.inertia * v[-3:]
    return ca.Function("connection", [q, v], [L, h])


def reduced(assembly, locked):
    """B is constant for pure couples at locked limb ports or with hull ports only."""
    n = assembly.n
    x = ca.SX.sym("x", 7)
    q = ca.SX.sym("q", n)
    v = ca.SX.sym("v", n + 3)
    moment = ca.SX.sym("moment", 3)
    I, h = connection(assembly)(assembly.start[:n] if locked else q, v)
    scale = assembly.scale
    H = x[4:] * scale
    omega = ca.inv(I) @ (H - h)
    vector = x[1:4]
    rhs = ca.vertcat(
        -0.5 * ca.dot(omega, vector),
        0.5 * (x[0] * omega + ca.cross(vector, omega)),
        (moment - ca.cross(omega, H)) / scale,
    )
    return ca.Function("reduced", [x, q, v, moment], [rhs, omega])


def check_identity(assembly, seed=5841, count=8):
    """Independent angular-momentum matrix at nonzero phase, velocities and joint angles."""
    from .plant import momentum

    rng = np.random.default_rng(seed)
    r = assembly.rig
    fun = connection(assembly)
    for _ in range(count):
        q = rng.uniform(*r.range)
        v = rng.uniform(-r.speed, r.speed)
        I, h = fun(q[:-3], v)
        _, A = momentum(r.m, q)
        if not (
            np.allclose(I, A[:, :3], rtol=1e-10, atol=1e-7)
            and np.allclose(np.array(h).ravel(), A[:, 3:] @ v, rtol=1e-10, atol=1e-7)
        ):
            raise ArithmeticError("Inconsistent momentum map")
