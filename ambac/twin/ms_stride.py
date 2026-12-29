"""Flight-phase running with an unactuated trunk and alternating contacts.

The coarse planner uses cubic joint splines and whole-body Newton-Euler
balance. MuJoCo later integrates a different, compliant contact model with
actuator torques only. Coordinates are metres and radians, Z up, X forward.
"""

from dataclasses import dataclass
from functools import lru_cache

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .common import D2R, G0
from .ms_bound import TORQUE_NM
from .ms_walk import Gait, forward, plant, smooth
from .surface import sole_geometry

# Short-duration limits, shared with the hurdle test. Lower-limb roll and
# twist axes have less authority than the hip and knee extensors.
RATE = np.array([360, 210, 240, 350] * 2 + [660, 200, 200, 660, 240, 460] * 2) * D2R
EFFORT = TORQUE_NM.copy()


def vehicle(key, dt=0.0005):
    m = plant(key, Gait(), dt=dt)[0] if isinstance(key, str) else key.plant(dt)
    m.actuator_ctrlrange[:] = np.column_stack([-EFFORT, EFFORT])
    return m


def corners(m):
    soles, pad, _ = sole_geometry(m)
    return soles[:, None, :] + np.array([[x * pad[0], y * pad[1], 0] for x in (-1, 1) for y in (-1, 1)])


@lru_cache(maxsize=4)
def dynamics(key, linear=False):
    """World-vector recursive inverse dynamics. Contact loads use body weights."""
    import casadi as ca

    m = vehicle(key)
    if (
        not np.allclose(m.body_quat[:, 0], 1)
        or np.any(m.jnt_pos)
        or np.any(m.dof_armature)
        or np.any(m.dof_damping)
        or not np.allclose(m.jnt_type[1:], int(mj.mjtJoint.mjJNT_HINGE))
    ):
        raise ValueError("Unexpected biped kinematics")
    q, v, a = [ca.SX.sym(c, 26) for c in "qva"]
    feet = [m.body("foot_" + k).id for k in "lr"]
    ground = ca.SX.sym("support", 3, 8)
    pts = corners(m)
    bw = m.body_mass.sum() * G0

    def hinge(r, w, alpha, axis, k):
        skew = ca.skew(axis)
        joint = r @ axis
        u = joint * v[k]
        return (
            r @ (ca.SX.eye(3) + ca.sin(q[k]) * skew + (1 - ca.cos(q[k])) * (skew @ skew)),
            w + u,
            alpha + joint * a[k] + ca.cross(w, u),
        )

    def point(acc, w, alpha, delta):
        return acc + ca.cross(alpha, delta) + ca.cross(w, ca.cross(w, delta))

    trunk = (ca.SX.eye(3), ca.SX.zeros(3), ca.SX.zeros(3))
    for i in (2, 1, 0):
        trunk = hinge(*trunk, np.eye(3)[i], 3 + i)
    state = {1: (*trunk, q[:3], a[:3] - m.opt.gravity)}
    centres = []
    forces = {}
    moments = {}
    axes = {}
    sole = []
    orientation = []
    for i in range(1, m.nbody):
        if i > 1:
            rp, wp, ap, xp, accp = state[m.body_parentid[i]]
            offset = rp @ m.body_pos[i]
            axis = m.jnt_axis[i - 1]
            axes[i] = rp @ axis
            state[i] = (*hinge(rp, wp, ap, axis, i + 4), xp + offset, point(accp, wp, ap, offset))
        r, w, alpha, x, acc = state[i]
        rel = r @ m.body_ipos[i]
        centres.append((x + rel) * m.body_mass[i])
        mat = r @ Rotation.from_quat(m.body_iquat[i], scalar_first=True).as_matrix()
        inertia = mat @ ca.diag(m.body_inertia[i]) @ mat.T
        forces[i] = point(acc, w, alpha, rel) * m.body_mass[i]
        moments[i] = inertia @ alpha + ca.cross(w, inertia @ w) + ca.cross(rel, forces[i])
        if i in feet:
            side = feet.index(i)
            orientation.append(r)
            for j, p in enumerate(pts[side]):
                arm = r @ p
                sole.append(x + arm)
                f = ground[:, side * 4 + j] * bw
                forces[i] -= f
                moments[i] -= ca.cross(arm, f)
    tau = ca.SX.zeros(20)
    for i in reversed(range(2, m.nbody)):
        j = m.body_parentid[i]
        tau[i - 2] = ca.dot(moments[i], axes[i])
        forces[j] += forces[i]
        moments[j] += moments[i] + ca.cross(state[i][3] - state[j][3], forces[i])
    foot_velocity = ca.horzcat(*[ca.vertcat(ca.jtimes(state[i][3], q, v), state[i][1]) for i in feet])
    if linear:
        # Linearize the inverse equation including the geometric stiffness of
        # the applied contact wrenches. The first rows are world wrenches.
        residual = ca.vertcat(forces[1], moments[1], tau)
        data = ca.horzcat(q, v, a)
        jac = ca.jacobian(residual, data)
        foot_acc = ca.jtimes(foot_velocity, q, v) + ca.jtimes(foot_velocity, v, a)
        contact = ca.jacobian(foot_acc, data)
        return ca.Function("linearize", [q, v, a, ground], [jac, contact])
    return ca.Function(
        "rne",
        [q, v, a, ground],
        [
            ca.vertcat(forces[1] / bw, moments[1] / (bw * 8)),
            tau,
            ca.horzcat(*sole),
            ca.horzcat(*orientation),
            sum(centres) / m.body_mass.sum(),
            foot_velocity,
        ],
    )


@dataclass(frozen=True)
class Pace:
    key: str = "rx78"
    h: float = 0.08
    support: int = 6
    flight: int = 4
    speed: float = 10.0
    lean: float = 17.0

    @property
    def step(self):
        return self.support + self.flight

    @property
    def stride(self):
        return self.step * self.h * self.speed


# Reflect about the centreline, then advance one step. Left and right
# joint signs already account for mirrored axes in the registered robots.
SWAP = np.r_[0:6, 10:14, 6:10, 20:26, 14:20]
SIGN = np.ones(26)
SIGN[[1, 3, 5]] = -1


def mirror(q, length):
    return q[..., SWAP] * SIGN + np.eye(26)[0] * length


def guess(p, i):
    cycle = (i - p.support / 2) / p.step
    swing = np.sin(cycle * np.pi)
    lean = p.lean * D2R
    arm = []
    leg = []
    for side in (1, -1):
        beat = side * swing
        arm.extend([-20 + 45 * beat, 20, -10, 76 + 16 * beat])
        phase = (i - (0 if side == 1 else p.step)) % (2 * p.step)
        # A high heel under the pelvis in recovery and a bent supporting leg.
        f = np.clip((phase - p.support) / (2 * p.step - p.support), 0, 1)
        knee = 44 + 49 * np.sin(np.pi * f) ** 2
        hip = p.lean + 0.61 * knee - 24 * beat
        leg.extend([hip, 4, 0, knee, 4, hip - p.lean - knee + 25 * np.sin(np.pi * f) ** 2])
    return np.r_[
        p.stride * cycle,
        0,
        9.0 - 0.23 * np.cos(2 * np.pi * cycle),
        0,
        lean,
        0,
        np.array(arm + leg) * D2R,
    ]


def node(opt, m, p, rho, prev, cur, nxt, support, side):
    import casadi as ca

    step = p.step
    cost = 0
    if support:
        f = opt.variable(3, 4)
        opt.subject_to(f[2, :] >= 0)
        # Inscribed friction pyramid, includes a margin for tracking.
        for phi in np.arange(8) * np.pi / 4:
            opt.subject_to(np.cos(phi) * f[0, :] + np.sin(phi) * f[1, :] <= 0.55 * f[2, :])
        opt.set_initial(f, np.tile([[0], [0], [step / ((p.support - 1) * 4)]], 4))
        cost += 0.12 * ca.sumsqr(f)
    else:
        f = ca.DM.zeros(3, 4)
    x = (prev + 4 * cur + nxt) / 6
    v = (nxt - prev) / (2 * p.h)
    a = (nxt - 2 * cur + prev) / p.h**2
    ground = ca.horzcat(f, ca.DM.zeros(3, 4)) if side == 0 else ca.horzcat(ca.DM.zeros(3, 4), f)
    r, tau, points, R, _, foot_v = rho(x, v, a, ground)
    opt.subject_to(r == 0)
    opt.subject_to(opt.bounded(-0.92, tau / EFFORT, 0.92))
    opt.subject_to(opt.bounded(-0.92, v[6:] / RATE, 0.92))
    opt.subject_to(opt.bounded(m.jnt_range[1:, 0] + 0.025, x[6:], m.jnt_range[1:, 1] - 0.025))
    opt.subject_to(opt.bounded(-0.44, x[3:6], 0.8))
    return x, v, a, tau, points, R, foot_v, f, ground, cost


def problem(p, debug=False):
    import casadi as ca

    m = vehicle(p.key)
    rho = dynamics(p.key)
    opt = ca.Opti()
    step = p.step
    q = opt.variable(26, step)
    _, _, width = sole_geometry(m)
    foot = np.array([0.28, width + 0.22, 0])

    def at(i):
        k, j = divmod(i, step)
        if k % 2:
            return q[SWAP.tolist(), j] * SIGN + np.eye(26)[0] * (p.stride * k)
        return q[:, j] + np.eye(26)[0] * (p.stride * k)

    cost = 0
    forces = []
    for i in range(step):
        x, v, a, tau, points, R, foot_v, f, ground, penalty = node(
            opt, m, p, rho, at(i - 1), at(i), at(i + 1), 0 < i < p.support, 0
        )
        forces.append(f)
        cost += penalty
        ref = guess(p, i)
        opt.set_initial(q[:, i], ref)
        scale = np.r_[
            1,
            0.36,
            0.52,
            0.12,
            0.15,
            0.18,
            [0.34, 0.15, 0.21, 0.4] * 2,
            [0.6, 0.16, 0.23, 0.55, 0.16, 0.6] * 2,
        ]
        cost += ca.sumsqr((x - ref) / scale)
        cost += 0.004 * ca.sumsqr(a[:3]) + 0.00065 * ca.sumsqr(a[3:]) + 0.25 * ca.sumsqr(tau / EFFORT)
        cost += 0.24 * ca.sumsqr(v[:2] - [p.speed, 0])
        for j in range(2):
            u = (i - j * step) % (2 * step)
            sole_points = points[:, 4 * j : 4 * j + 4]
            midpoint = ca.sum2(sole_points) / 4
            orientation = R[:, 3 * j : 3 * j + 3]
            if u <= p.support:
                if u in [0, p.support]:
                    opt.subject_to(foot_v[:, j] == 0)
                opt.subject_to(midpoint == foot)
                opt.subject_to(ca.vertcat(orientation[2, 0], orientation[2, 1], orientation[1, 0]) == 0)
                opt.subject_to(orientation[2, 2] > 0.5)
            else:
                t = (u - p.support) / (2 * step - p.support)
                lift = np.sin(np.pi * t) ** 2
                opt.subject_to(sole_points[2, :] >= 0.94 * lift**1.6)
                cost += 2.4 * (midpoint[2] - 4.1 * lift) ** 2
                cost += 8 * (orientation[2, 0] + 0.78 * lift) ** 2
                opt.subject_to((1 - 2 * j) * midpoint[1] >= width - 0.08)
    for i in range(step):
        cost += 0.000008 * ca.sumsqr((at(i + 2) - 3 * at(i + 1) + 3 * at(i) - at(i - 1)) / p.h**3)
        if 0 < i <= p.support:
            cost += 0.8 * ca.sumsqr(forces[i] - forces[i - 1])
    opt.minimize(cost)
    opt.solver(
        "ipopt",
        {"print_time": debug},
        {"print_level": 5 if debug else 0, "sb": "yes", "max_iter": 130, "tol": 2e-6},
    )
    sol = opt.solve()
    return sol.value(q).T, np.array([sol.value(f) for f in forces])


def sample(x, h, t):
    from scipy.interpolate import BSpline

    # The n intervals use n+3 coefficients, including the two ghost knots.
    curve = BSpline(np.arange(-3, len(x) + 1) * h, x, 3, extrapolate=False)
    q = curve(t)
    v = curve(t, 1)
    R = Rotation.from_euler("xyz", q[:, 3:6])
    roll, pitch = q[:, 3], q[:, 4]
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    dr, dp, dy = v[:, 3:6].T
    w = np.column_stack((dr - sp * dy, cr * dp + sr * cp * dy, -sr * dp + cr * cp * dy))
    return dict(
        q=np.column_stack((q[:, :3], R.as_quat(scalar_first=True), q[:, 6:])),
        dq=np.column_stack((v[:, :3], w, v[:, 6:])),
        coord=q,
        vel=v,
        acc=curve(t, 2),
    )


def repeated(p, x, f, count):
    u = []
    g = []
    for i in range(-1, len(x) * count + 2):
        j, k = divmod(i, len(x))
        a = x[k].copy()
        a[0] += p.stride * j
        if j % 2:
            a = mirror(a, 0)
        u.append(a)
        b = np.zeros((3, 8))
        b[:, :4] = f[k]
        if j % 2:
            b = np.column_stack((b[:, 4:], b[:, [1, 0, 3, 2]])) * np.array([[1], [-1], [1]])
        g.append(b)
    return np.array(u), np.array(g[1:-1])


def evaluate(p, x, f, t):
    ref = sample(x, p.h, t)
    n = len(t)
    idx = np.minimum(np.floor(t / p.h).astype(int), len(f) - 2)
    w = (t / p.h - idx)[:, None, None]
    fs = (1 - w) * f[idx] + w * f[idx + 1]
    fn = dynamics(p.key).map(n, "serial")
    r, tau, pts, _, com, _ = fn(
        ref["coord"].T, ref["vel"].T, ref["acc"].T, fs.transpose(1, 0, 2).reshape(3, -1)
    )
    return dict(
        t=t,
        **ref,
        residual=np.array(r).T,
        tau=np.array(tau).T,
        points=np.array(pts).T.reshape(n, 2, 4, 3),
        com=np.array(com).T,
        forces=fs,
    )


def euler_map(angle, vel):
    # Angular velocity of the free joint is expressed in its body frame.
    r, p, _ = angle
    cr, sr, cp, sp = np.cos(r), np.sin(r), np.cos(p), np.sin(p)
    E = np.array([[1, 0, -sp], [0, cr, sr * cp], [0, -sr, cr * cp]])
    _, u, w = vel
    D = np.array(
        [
            [0, -cp * w, 0],
            [-sr * u + cr * cp * w, -sr * sp * w, 0],
            [-cr * u - sr * cp * w, -cr * sp * w, 0],
        ]
    )
    return E, D


def regulator(p, ref, *, strength=1, output=None):
    """Finite-horizon TVLQR on the free and single-support tangent systems."""
    kinematics = dynamics(p.key, True)
    h = ref["t"][1]
    unit = 1.0e6
    Q0 = np.r_[[14, 22, 24, 95, 90, 85], np.full(8, 22), np.full(12, 62)]
    Q = np.diag(np.r_[Q0, Q0 * 0.062] ** 2) * strength**2
    S = np.eye(20)
    H = Q.copy() * 10.0
    seq = []
    for i, coord in enumerate(ref["coord"][:-1]):
        v = ref["vel"][i]
        E, D = euler_map(coord[3:6], v[3:6])
        f = ref["forces"][i]
        L, J = [np.array(r) for r in kinematics(coord, v, ref["acc"][i], f)]
        L /= unit
        b = np.c_[-L[:, :52], np.eye(26)[:, 6:]]
        M = L[:, 52:]
        w = ref["forces"][i + 1][2] + f[2]
        support = np.argmax(w.reshape(2, -1).sum(1))
        proj = np.eye(52)
        if w.sum() > 0.02:
            J = J[6 * support : 6 * support + 6, :]
            # Six reaction components at the planted ankle.
            JT = J[:, 52:].T.copy()
            JT[3:6] = np.linalg.solve(E.T, JT[3:6])
            C = np.block([[M, -JT], [J[:, 52:], np.zeros((6, 6))]])
            A = np.linalg.solve(C, np.vstack([b, np.c_[-J[:, :52], np.zeros((6, 20))]]))[:26]
            impact = np.linalg.solve(C, np.vstack([np.zeros((26, 52)), -J[:, 26:]]))[:26]
            proj[26:] += impact
        else:
            A = np.linalg.solve(M, b)
        T = np.eye(52)
        T[:26, 26:] = np.eye(26) * h
        F = np.c_[T, np.zeros((52, 20))] + np.vstack([A * 0.5 * h * h, A * h])
        F = F @ np.block([[proj, np.zeros((52, 20))], [np.zeros((20, 52)), S]])
        # The map from Euler perturbations to MuJoCo tangent coordinates.
        W = np.eye(52)
        W[3:6, 3:6] = W[29:32, 29:32] = np.linalg.inv(E)
        W[29:32, 3:6] = -W[3:6, 3:6] @ D @ W[3:6, 3:6]
        seq.append((F[:, :52], F[:, 52:], W))
    gain = np.empty((len(seq), 20, 52))
    for i in reversed(range(len(seq))):
        A, B, W = seq[i]
        K = np.linalg.solve(S + B.T @ H @ B, B.T @ H @ A)
        gain[i] = unit * K @ W
        H = Q + A.T @ H @ (A - B @ K)
        if output is not None:
            # A task-space output in the same Euler chart as the state cost.
            H[:26, :26] += output[i].T @ output[i]
        H = (H + H.T) / 2
    return gain


def stride_feedback(ref, gain, dt, balance):
    """Retiming and posture feedback share one law in execution and sensor replay."""
    from scipy.interpolate import CubicSpline

    end = ref["t"][-1]
    count = round(end / dt)
    t = np.arange(count + 1) * dt
    q, dq, nominal = [CubicSpline(ref["t"], ref[k])(t) for k in ("q", "dq", "tau")]
    q[:, 3:7] /= np.linalg.norm(q[:, 3:7], axis=1, keepdims=True)
    gain_index = np.minimum(len(gain) - 1, (t / ref["t"][1] + 1e-6).astype(int))
    extra = np.zeros(count + 1)
    applied = q.copy()
    corrected = dq.copy()
    gain_at = gain_index.copy()
    # Predict when the falling COM will cross the next stance's nominal
    # height. Retime the swing with a smooth phase correction. No pose reset.
    intervals = np.flatnonzero(np.diff(np.r_[0, ref["forces"][:, 2].sum(1) < 1e-5, 0]))
    checks = {}
    for a, b in intervals.reshape(-1, 2):
        if b < len(ref["t"]) and ref["t"][b - 1] - ref["t"][a] > 1:
            checks[round(ref["t"][(a + b) // 2] / dt)] = b - 1

    def phase(i, m, d, q_cmd, dq_cmd, tau):
        if i not in checks or (balance and balance.mode == "joint"):
            return
        k = checks[i]
        time = ref["t"][k]
        v = d.subtree_linvel[1, 2]
        distance = d.subtree_com[1, 2] - ref["com"][k, 2]
        predicted = t[i] + (v + np.sqrt(max(v * v + 2 * G0 * distance, 0))) / G0
        lead = np.clip(time - predicted, -0.035, 0.035)
        idx = np.arange(i, min(count, round((time + 1.14) / dt)))
        extra[idx] = lead * smooth((t[idx] - t[i]) / 0.55) * smooth((time + 1.14 - t[idx]) / 0.68)
        k0 = idx + extra[idx] / dt
        j = np.minimum(k0.astype(int), count - 1)
        fraction = (k0 - j)[:, None]

        def interp(array):
            return array[j] + fraction * (array[j + 1] - array[j])

        applied[idx] = interp(q)
        applied[idx, 3:7] /= np.linalg.norm(applied[idx, 3:7], axis=1, keepdims=True)
        corrected[idx] = interp(dq)
        q_cmd[idx] = applied[idx]
        dq_cmd[idx] = corrected[idx]
        tau[idx] = interp(nominal)
        gain_at[idx] = gain_index[j]

    delta = np.empty(52)

    def act(i, m, d, u):
        mj.mj_differentiatePos(m, delta[:26], 1, d.qpos, applied[i])
        delta[26:] = corrected[i] - d.qvel
        if balance is not None:
            balance.adjust(i, delta)
        if balance is None or balance.mode != "joint":
            u = u + gain[gain_at[i]] @ delta
        if balance is not None:
            u = balance.clearance_feedback(i, m, d, u)
        # Inverse dynamics specifies the total joint moment. For the shoulder
        # support MuJoCo applies the spring load itself, so only command the
        # remainder at the motor, before the actuator limit check.
        if m.ntendon:
            u -= d.qfrc_passive[6:]
        return u

    return t, extra, phase, act


def execute(m, ref, gain, dt, *, servo, execution=None, balance=None, external=None):
    if execution is not None and execution.balance is not balance:
        raise ValueError("Balance skill and execution profile differ")

    t, extra, phase, act = stride_feedback(ref, gain, dt, balance)
    z = forward(
        m,
        ref,
        t,
        servo=servo,
        disturb=act,
        adjust=phase,
        execution=execution,
        balance=balance,
        external=external,
    )
    z["phase"] = extra
    if balance is not None:
        balance.finish(z)
    return z


def shift(x, dx):
    y = x.copy()
    y[..., 0] += dx
    return y


def bridge(p, run, end, sprint, air=0, debug=False, warm=None):
    """Connect two moving strides through takeoff and recovery or acceleration.

    The first and last three spline coefficients are taken from mid-flight
    in the adjacent runs, matching position, velocity and acceleration.
    """
    import casadi as ca

    if p.h != end.h or p.key != end.key:
        raise ValueError("Incompatible runs")
    h = p.h
    n = p.flight // 2
    cut = end.flight // 2
    left = n
    off = left + p.support
    contact = off + (air or p.flight)
    release = contact + end.support
    last = release + end.flight - cut
    u = left + p.support / 2
    w = contact + end.support / 2
    distance = (w - u) * h * (end.speed + p.speed) / 2
    start = shift(repeated(p, *run, 2)[0], -2 * p.stride)
    finish = shift(repeated(end, *sprint, 2)[0], distance - end.stride)
    boundary = start[-n - 3 : -n] if n else start[-3:]
    final = finish[-cut - 3 : -cut] if cut else finish[-3:]
    m = vehicle(p.key)
    width = sole_geometry(m)[2]
    rho = dynamics(p.key)
    opt = ca.Opti()
    inner = opt.variable(26, last - 3)
    # Allow a longer acceleration step and discourage toe taps on the
    # narrower RX stance. Keep the other connectors at nominal length.
    adjust_step = not air and p.key == "rx78"
    offset = opt.variable() if adjust_step else ca.DM(0)
    if adjust_step:
        opt.subject_to(opt.bounded(-1.5, offset, 1.5))
    q = ca.horzcat(boundary.T, inner, final.T + ca.repmat(offset * np.eye(26)[0], 1, 3))
    cost = 4 * offset**2
    loads = [ca.DM.zeros(3, 8)]
    targets = []
    for j, centre in enumerate([0, distance]):
        position = opt.variable(2)
        opt.set_initial(position, [centre + 0.28, width + 0.22])
        cost += 20 * (position[0] - centre - 0.28) ** 2 + 40 * (position[1] - width - 0.22) ** 2
        opt.subject_to(opt.bounded(width - 0.36, position[1], width + 0.65))
        targets.append(ca.vertcat(position[0], (1 - 2 * j) * position[1], 0))
    for i in range(1, last):
        side = int(i > (off + contact) / 2)
        entry, exit_ = [(left, off), (contact, release)][side]
        x, v, a, tau, points, R, foot_v, f, ground, c = node(
            opt, m, p, rho, q[:, i], q[:, i + 1], q[:, i + 2], entry < i < exit_, side
        )
        if p.key == "zaku" and air and left <= i <= release:
            opt.subject_to(x[7] >= 22.5 * D2R)
            opt.subject_to(x[11] >= 21 * D2R)
            opt.subject_to(x[8] >= -12 * D2R)
            opt.subject_to(x[12] >= -12 * D2R)
        if adjust_step and entry < i < exit_:
            envelope = np.sin(np.pi * (i - entry) / (exit_ - entry))
            pressure = ca.sum2(f[2, :])
            opt.subject_to(pressure >= 0.8 * envelope)
            cost += 1.5 * (pressure - 2.8 * envelope) ** 2
        loads.append(ground)
        cost += c + 0.5 * ca.sumsqr(ground - loads[-2])
        progress = np.clip((i - u) / (w - u), 0.0, 1.0)
        vx = (1 - progress) * p.speed + progress * end.speed
        horizontal = (
            (i - u) * p.speed * h
            + 0.5 * (end.speed - p.speed) * h * (w - u) * progress**2
            + max(0, i - w) * h * (end.speed - p.speed)
        )
        t = np.clip((i - off) / (contact - off), 0.0, 1.0)
        phase = (
            i - left if i <= off else i - contact + p.step if i >= contact else p.support + t * p.flight
        )
        ref = guess(p, phase)
        ref[0] = horizontal
        if air:
            # Drive the free knee up and trail the other foot, then reach
            # forward and reverse the arms before landing.
            arc = np.sin(np.pi * t) ** 2
            ref[2] += G0 * 0.5 * t * (1 - t) * (air * h) ** 2
            ref[4] += 0.2 * arc - 0.11 * np.sin(np.pi * 2 * t)
            ref[6:] = (1 - arc) * ref[6:] + arc * D2R * np.array(
                [51, 26, -15, 87, -71, 22, -9, 43, 51, 8, 0, 107, 3, -15, 91, 7, 0, 92, 4, -9]
            )
        else:
            ref[4] += D2R * ((end.lean - p.lean) * progress + 9 * np.sin(progress * np.pi))
            ref[2] -= 0.45 * np.sin(np.pi * progress)
        if 2 <= i <= last - 2:
            opt.set_initial(inner[:, i - 2], ref)
        scale = np.r_[
            1,
            0.62,
            0.9,
            0.23,
            0.2,
            0.21,
            [0.4, 0.19, 0.3, 0.5] * 2,
            [0.57, 0.19, 0.3, 0.55, 0.21, 0.56] * 2,
        ]
        cost += (
            ca.sumsqr((x - ref) / scale)
            + 0.004 * ca.sumsqr(a[:3])
            + 0.00065 * ca.sumsqr(a[3:])
            + 0.25 * ca.sumsqr(tau / EFFORT)
        )
        cost += 0.24 * ca.sumsqr(v[:2] - [vx, 0])
        if i < last - 1:
            cost += 0.000008 * ca.sumsqr(
                (q[:, i + 3] - 3 * q[:, i + 2] + 3 * q[:, i + 1] - q[:, i]) / h**3
            )
        for j, (lo, hi) in enumerate(((left, off), (contact, release))):
            feet = points[:, 4 * j : 4 * j + 4]
            middle = ca.sum2(feet) / 4
            rot = R[:, 3 * j : 3 * j + 3]
            if lo <= i <= hi:
                if i in [lo, hi]:
                    opt.subject_to(foot_v[:, j] == 0)
                opt.subject_to(middle == targets[j])
                opt.subject_to(ca.vertcat(rot[2, 0], rot[2, 1], rot[1, 0]) == 0)
                opt.subject_to(rot[2, 2] > 0.5)
            else:
                delta = min(abs(i - lo), abs(i - hi)) * h
                lift = np.sin(np.pi / 2 * min(delta / 0.53, 1.0)) ** 2
                # Fade the swing target near the fixed incoming/outgoing spline.
                if (j == 1 and i < left) or (j == 0 and i > release):
                    lift *= 0.3
                if (j == 1 and i < off) or (j == 0 and i > contact):
                    lift *= min(1, (i + 4) / (left + 10), (last - i + 4) / (last - release + 10))
                opt.subject_to(feet[2, :] >= 0.35 * lift**1.65)
                opt.subject_to((1 - 2 * j) * middle[1] >= width + (0.04 if adjust_step else -0.28))
                if adjust_step:
                    opt.subject_to((1 - 2 * j) * feet[1, :] >= 0.065)
                if not air or i < off or i > contact:
                    cost += 1.1 * (middle[2] - 3.4 * lift) ** 2 + 5 * (rot[2, 0] + 0.68 * lift) ** 2
                else:
                    cost += 0.28 * (middle[2] - ref[2] + 9 - 3 * lift) ** 2
                    if 0.30 < t < 0.70:
                        opt.subject_to(feet[2, :] >= 3.8)
    loads.append(ca.DM.zeros(3, 8))
    if warm is not None and len(warm) == last + 3:
        opt.set_initial(inner, warm[3:-3].T)
    elif warm is not None:
        if 2 * len(warm) - 3 != last + 3:
            raise ValueError("Expected a matching grid or a half-resolution warm start")
        # Cubic B-spline subdivision on the half grid.
        fine = np.empty((2 * len(warm) - 3, 26))
        fine[::2] = 0.5 * (warm[:-1] + warm[1:])
        fine[1::2] = (warm[:-2] + 6 * warm[1:-1] + warm[2:]) / 8
        opt.set_initial(inner, fine[3:-3].T)
    opt.minimize(cost)
    opt.solver(
        "ipopt",
        {"print_time": debug},
        {"print_level": 5 if debug else 0, "sb": "yes", "max_iter": 110, "tol": 3e-6},
    )
    sol = opt.solve()
    controls = sol.value(q).T
    forces = np.array([sol.value(f) for f in loads])
    return controls, forces, distance + (sol.value(offset) if adjust_step else 0)


def sequence(p, run, end, sprint, link, before=4, after=4):
    if before < 2 or after < 2 or before % 2 or after % 2:
        raise ValueError("Use pairs of strides")
    a, fa = repeated(p, *run, before)
    b, fb = repeated(end, *sprint, after + 2)
    x, f, dx = link
    i = before * p.step - p.flight // 2
    j = 2 * end.step - end.flight // 2
    x = shift(x, before * p.stride)
    b = shift(b, before * p.stride + dx - end.stride)
    np.testing.assert_allclose(a[i : i + 3], x[:3], atol=1.0e-7)
    np.testing.assert_allclose(b[j : j + 3], x[-3:], atol=1.0e-7)
    return np.vstack((a[:i], x, b[j + 3 :])), np.vstack((fa[:i], f, fb[j + 1 :]))


def combined(p, run, end, sprint, jump, acceleration):
    """One uninterrupted reference. Neither the controller nor the simulator resets."""
    x, f = sequence(p, run, p, run, jump, before=4, after=2)
    y, g = sequence(p, run, end, sprint, acceleration, before=2, after=6)
    cut = len(x) - 2 * p.step - 3
    y = shift(y, x[cut, 0] - y[0, 0])
    np.testing.assert_allclose(x[cut : cut + 3], y[:3], atol=1.0e-7)
    return np.vstack((x[:cut], y)), np.vstack((f[:cut], g))
