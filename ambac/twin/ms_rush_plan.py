"""Throw, slew and accelerate with both hands occupied on the surveyed RX.

Select one static thrust trim by co-optimizing the 12 leg coordinates, the
two backpack directions and six physical throttle settings. The direction
of the left handle is a pointing constraint, not a fictitious thrust vector.
All rotations mapping body vectors to the launch frame are active rotations.
"""

from types import SimpleNamespace

import numpy as np
from scipy.optimize import least_squares, minimize, root
from scipy.spatial.transform import Rotation

from ..spatial import Connection
from .common import D2R, fk
from .condition import assemble
from .flight import PERIOD, norm
from .impulse import Throw
from .ms_armed import DURATION, Trial
from .ms_model import SABER_PROFILE
from .ms_trim import FLIGHT
from .ms_vector import MainDrive, degrees, validate
from .payload import free_plate
from .slew import step

START = Rotation.from_euler("y", 75.0, degrees=True)
YAW, ROLL, TILT = -4.0, 3.0, 27.0
GIMBAL_S = 1.04
SETTLE_S = 2 * PERIOD
BURN_S = 4.8
COAST_S = 1.0
MARGIN = 0.985


def ray(deg):
    return np.array([np.sin(deg * D2R), 0.0, np.cos(deg * D2R)])


def target(tilt=TILT):
    """World pose. Tilt is measured from body +Z, toward the chest (+X)."""
    return Rotation.from_euler("ZXY", [YAW, ROLL, 90.0 - tilt], degrees=True)


FORWARD = target().apply(ray(TILT))


def rig(folder, *, retain=False):
    spec = Trial()
    pair = tuple(
        assemble(SABER_PROFILE, right_hand=spec.hand, left_shield_kg=m, physical=True)
        for m in (spec.shield_kg, None)
    )
    shield = free_plate(pair[0].plant.parts["fore_l"][-1], folder)
    active = pair[0] if retain else pair[1]
    retained = active.vehicle("native", blocked=FLIGHT["rx78"][2])
    drive = MainDrive(retained, validate(active, {}))
    return pair, (pair[0].vehicle("native"), retained, shield), drive


def export_rigs(folder):
    """Export the two mass distributions and the independently moving shield."""
    from .build import urdf
    from .ms_audit import contact_file

    folder.mkdir(parents=True, exist_ok=True)
    pair, _, _ = rig(folder)
    for label, craft in zip(("loaded", "retained"), pair, strict=True):
        p = craft.plant
        urdf("rx78_" + label, p.blocks, p.ports, folder / (label + ".urdf"), table=p.joints)
        contact_file(craft, folder / (label + ".xml"))


def aim_hand(plant, direction):
    """Hold elbow flexion. Point the left-hand socket using pitch and roll."""
    arm = np.array([8.0, 34.0, 1.0, 78.0, 0.0, -36.0, 28.0, 18.0, 24.0])
    if plant.joints[5].name == "wrist_pitch_l":
        arm = np.insert(arm, 5, 0.0)

    def error(y):
        q = plant.q.copy()
        arm[[0, 4]] = y
        q[: len(arm)] = arm * D2R
        return fk(plant.joints, q)["fore_l"][1][:, 0] - direction

    sol = least_squares(error, arm[[0, 4]], gtol=1.0e-12)
    if not sol.success or norm(error(sol.x)) > 1.0e-7:
        raise ValueError("Handle axis cannot follow specified direction")
    return np.round(arm, 6) * D2R


def solve_trim(craft, r, drive, tilt=TILT):
    """A local, conditioned maximum. The last six variables are valve fractions."""
    direction = ray(tilt)
    arms = aim_hand(craft.plant, direction)
    seed = np.deg2rad([17, 23, 0, 55, 0, 28])
    scale = 1 / np.deg2rad([13.0, 11.0, 21.0, 20.0, 6.0, 5.0])
    ids = np.flatnonzero(~r.aux)
    caps = r.cap[ids]  # kN
    limit = np.tan((drive.half - 0.2) * D2R)

    def state(y):
        q = np.r_[arms, y[:12]]
        axes = drive.directions(y[12:16].reshape(2, 2))
        r.steering_axes = axes
        wrench = r.at(q).B[:, ids] @ (caps * y[16:])
        return q, axes, wrench

    def equalities(y):
        w = state(y)[2]
        return np.r_[w[1], w[0] * direction[2] - w[2] * direction[0], w[3:]] / 500.0

    def cone(y):
        return (limit**2 - np.sum(y[12:16].reshape(2, 2) ** 2, axis=1)) * 10

    def cost(y):
        w = state(y)[2]
        leg = (y[:12] - np.tile(seed, 2)) * np.tile(scale, 2)
        gimbal = y[12:16] - [0.256, 0, 0.256, 0]
        return (
            -w[:3] @ direction
            + 0.07 * norm(leg) ** 2
            + 0.08 * (gimbal @ gimbal) / 0.02**2
            + 0.005 * norm((1 - y[16:]) / 0.025) ** 2
        )

    leg_bounds = [(1, 43), (22, 34), (-24, 5), (24, 85), (-3, 3), (19, 34)]
    bounds = np.vstack(
        [np.deg2rad(leg_bounds * 2), [[0.255, 0.264], [-0.043, 0.043]] * 2, [[0.55, 1.0]] * 6]
    )
    initial = np.r_[seed, seed, 0.255, 0, 0.255, 0, np.full(6, 0.94)]

    def fit(factor):
        return minimize(
            lambda x: cost(x) * factor,
            initial,
            method="SLSQP",
            bounds=bounds,
            constraints=[dict(type="eq", fun=equalities), dict(type="ineq", fun=cone)],
            options=dict(ftol=1.0e-9, maxiter=125),
        )

    res = fit(1.0)
    if not res.success:
        # Rescale the kN objective on a stalled line search at full throttle.
        # Do not relax any cone, actuator or wrench constraint.
        res = fit(0.01)
    if not res.success:
        raise ArithmeticError(res.message)
    # SLSQP can stop with a millinewton-metre residual. With the valves
    # locked for the entire burst, polish it using only interior variables.
    free = np.minimum(res.x - bounds[:, 0], bounds[:, 1] - res.x) > 1.0e-5

    def polish(x):
        y = res.x.copy()
        y[free] = x
        return equalities(y)

    res.x[free] = least_squares(
        polish, res.x[free], bounds=bounds[free].T, gtol=1.0e-14, xtol=1.0e-14, ftol=1.0e-14
    ).x
    q, axes, w = state(res.x)
    limits = dict(zip(drive.names, axes.tolist(), strict=True))
    validate(craft, limits)
    if not drive.clear(drive.coordinates(axes)).all():
        raise ValueError("Unsafe backpack ignition angle")
    levels = np.zeros(r.ng)
    levels[ids] = res.x[16:] * r.caps[ids]
    acc = float(direction @ w[:3] * 1000 / r.mass)
    st = r.at(q, accel=direction * acc)
    effort = float(np.max(abs(st.tau - st.D @ levels) / r.effort))
    lo, hi = r.range
    if r.d.nefc or (q < lo).any() or (q > hi).any() or effort > 1.0:
        raise ValueError("Trim exceeds actuator or clearance limits")
    np.testing.assert_allclose(st.B @ levels, st.w, atol=1.0e-4)
    return dict(
        tilt_deg=tilt,
        q_deg=(q / D2R).tolist(),
        axes=limits,
        gimbal_deg=degrees(axes).tolist(),
        ports=[r.names[j] for j in ids],
        thrust_N=levels[ids].tolist(),
        acceleration_m_s2=acc,
        effort_ratio=effort,
        residual_Nm=float(norm(w[3:]) * 1000),
        effective_N=acc * r.mass,
        force_fraction=acc * r.mass / float(levels.sum()),
        sole_axes=st.n[r.leg].tolist(),
        direction=direction.tolist(),
        goal_wxyz=target(tilt).as_quat(scalar_first=True).tolist(),
    )


def relaxed_throw(plants, q, velocity, spin_weight=0.001):
    """Request a COM reaction, allowing some rotation for the upcoming turn.

    Penalize kinetic energy and the squared angular momentum of the retained
    craft. The velocity constraint is hard, with finite speed and travel.
    """
    planner = Throw(plants, q, DURATION, 0.0, 0.0, margin=0.02, regularizer=5000.0)
    v = np.asarray(velocity)
    if spin_weight is None:
        return planner.rates(v, np.zeros(3))
    D = planner.delta
    W = planner.cost * 1.0e-5 + spin_weight * planner.spin.T @ planner.spin
    K = np.linalg.solve(W, D.T)
    initial = K @ np.linalg.solve(D @ K, v)
    b = np.minimum(0.91 * plants[0].speed, planner.bounds)
    sol = minimize(
        lambda x: (0.5 * x @ W @ x, W @ x),
        initial,
        method="SLSQP",
        jac=True,
        bounds=np.c_[-b, b],
        constraints=dict(type="eq", fun=lambda x: 50 * (D @ x - v), jac=lambda x: 50 * D),
        options=dict(ftol=1.0e-10, maxiter=80),
    )
    if not sol.success or norm(D @ sol.x - v) > 1.0e-7:
        raise ValueError("Requested throw exceeds travel or speed limits")
    return sol.x


def transition(q0, q1, duration, t):
    s, v, a = step(np.clip(t / duration, 0, 1)[:, None])
    return SimpleNamespace(
        q=q0 + s * (q1 - q0), dq=v * ((q1 - q0) / duration), ddq=a * ((q1 - q0) / duration**2)
    )


def shoot(r, q0, q1, duration, initial, goal, spin, *, ref=None, compensation=0.0):
    """Solve for the intermediate angular momentum vector in inertial axes.

    Re-integrate I(q) w + B(q) qdot = R^T H on SO(3). This solution only
    supplies setpoints for the 25 Hz controller. It never sets a body pose.
    """
    n = round(duration / PERIOD)
    t = np.linspace(0, duration, 2 * n + 1)
    if ref is None:
        ref = transition(q0, q1, duration, t)
    elif len(ref.q) != len(t):
        raise ValueError("Expected a half-tick reference through the target")
    M, B = Connection(r.m).momentum(ref.q, ref.dq)
    inv = np.linalg.inv(M)
    s = t[:, None] / duration
    origin = (1 - s) * spin
    if compensation:
        # Carry part of the moving arm's momentum in the inertial target
        # frame. The rest contributes to attitude through AMBAC.
        origin += compensation * goal.apply(B)

    def integrate(v):
        H = origin + 4 * s * (1 - s) * (v * 1000.0)
        angles = np.zeros((len(t), 3))
        for _ in range(6):
            R = initial * Rotation.from_rotvec(angles)
            omega = (inv @ (R.inv().apply(H) - B)[..., None])[..., 0]
            current = Rotation.identity()
            for j, increment in enumerate((omega[1:] + omega[:-1]) * (PERIOD / 4), 1):
                current = current * Rotation.from_rotvec(increment)
                angles[j] = current.as_rotvec()
        return initial * Rotation.from_rotvec(angles), H, omega

    sol = root(lambda v: (goal.inv() * integrate(v)[0][-1]).as_rotvec(), np.zeros(3), tol=1.0e-7)
    if not np.isfinite(sol.x).all() or norm(sol.fun) > 1.0e-7:
        raise ArithmeticError("Failed to target the ignition attitude")
    R, H, w = integrate(sol.x)
    return SimpleNamespace(ref=ref, rotation=R, momentum=H, omega=w)


def valves(r, state, permitted, side_weight=0.25, side_N=0.0):
    """Match the moment exactly. Penalize translation without forcing pure couples.

    A nonnegative pair of slack variables per force axis gives an L1 penalty
    in kN. These six variables never reach the propulsion or fuel integrators.
    """
    ids = np.flatnonzero(permitted & r.aux & r.usable)
    if not len(ids):
        raise ValueError("No attitude jets available")
    slack = np.eye(6, 3)
    A = np.column_stack([state.B[:, ids], -slack, slack])
    A = np.vstack([A, np.r_[np.ones(len(ids)), np.zeros(6)]])
    rhs = np.r_[0.0, side_N, 0.0, state.w[3:]] * 0.001
    weight = 0.25 if side_N == 0 else 0.14
    costs = np.r_[r.cost[ids], np.tile([weight, side_weight, weight], 2)]
    cap = np.r_[r.cap[ids] * MARGIN, np.full(6, np.inf)]
    u = r.lp.solve(costs, A, np.r_[rhs, -np.inf], np.r_[rhs, r.bank * MARGIN * 0.001], cap)
    levels = np.zeros(r.ng)
    levels[ids] = np.maximum(0, u[:-6] * 1000)
    if (
        not np.isfinite(levels).all()
        or np.any(levels > r.caps * MARGIN + 1.0e-5)
        or levels.sum() > r.bank * MARGIN + 1.0e-5
        or norm(state.B[3:] @ levels - state.w[3:]) > 1.0e-4
    ):
        raise ArithmeticError("RCS moment allocation violates a physical bound")
    return levels
