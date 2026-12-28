"""Throw, slew and accelerate with both hands occupied on the surveyed RX.

Select one static thrust trim by co-optimizing the 12 leg coordinates, the
two backpack directions and six physical throttle settings. The direction
of the left handle is a pointing constraint, not a fictitious thrust vector.
All rotations mapping body vectors to the launch frame are active rotations.
"""


import numpy as np
from scipy.optimize import least_squares, minimize
from scipy.spatial.transform import Rotation

from .common import D2R, fk
from .condition import assemble
from .flight import PERIOD, norm
from .ms_armed import Trial
from .ms_model import SABER_PROFILE
from .ms_trim import FLIGHT
from .ms_vector import MainDrive, degrees, validate
from .payload import free_plate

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


def rig(folder):
    spec = Trial()
    pair = tuple(
        assemble(SABER_PROFILE, right_hand=spec.hand, left_shield_kg=m, physical=True)
        for m in (spec.shield_kg, None)
    )
    shield = free_plate(pair[0].plant.parts["fore_l"][-1], folder)
    retained = pair[1].vehicle("native", blocked=FLIGHT["rx78"][2])
    drive = MainDrive(retained, validate(pair[1], {}))
    return pair, (pair[0].vehicle("native"), retained, shield), drive


def aim_hand(plant, direction):
    """Hold elbow flexion. Point the left-hand socket using pitch and roll."""
    arm = np.array([8.0, 34.0, 1.0, 78.0, 0.0, -36.0, 28.0, 18.0, 24.0])

    def error(y):
        q = plant.q.copy()
        arm[[0, 4]] = y
        q[:9] = arm * D2R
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
    res = minimize(
        cost,
        initial,
        method="SLSQP",
        bounds=bounds,
        constraints=[dict(type="eq", fun=equalities), dict(type="ineq", fun=cone)],
        options=dict(ftol=1.0e-9, maxiter=125),
    )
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
