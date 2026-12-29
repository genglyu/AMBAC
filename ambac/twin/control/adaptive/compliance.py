"""Separate elastic displacement and radial speed using independent probe intervals."""

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.optimize import least_squares

from .body import PERIOD, STEP


def load_law(elastic, speed, damping, *, cable):
    """Loaded branch of the radial MuJoCo 4.2 fixtures, positive in tension.

    The cable's spatial tendon uses a smooth limit on velocity resistance.
    Compare this approximation against native passive forces in the tests.
    """
    resistance = damping * speed
    if cable:
        bound = np.maximum(1e-8, abs(elastic)) * np.where(speed > 0, 2.0, 1.0)
        resistance = resistance / np.hypot(1, resistance / bound)
    return elastic + resistance


def rates(distance, n, jumps=None):
    """Continuous piecewise-quadratic range over past command intervals.

    Each torque edge permits an acceleration jump. Keep the last interval
    entirely out of the training velocities, including its first derivative.
    """
    count = len(distance) - n
    phase = np.arange(count) * STEP / PERIOD
    ramp = np.maximum(phase[:, None] - np.arange((count - 1) // n), 0.0)
    basis = np.column_stack((np.ones(count), phase, ramp**2))
    target = distance[:count] - distance[0]
    if jumps is not None:
        # In the hinge basis the coefficient is half the radial acceleration
        # jump times PERIOD squared. Use the calibrated motor response as a
        # soft constraint. Neither end of the held-out pulse contributes.
        eye = np.eye(basis.shape[1])[3:, :]
        basis = np.vstack((basis, 1.5 * eye))
        target = np.r_[target, 1.5 * 0.5 * PERIOD**2 * jumps[1:-1]]
    coef = np.linalg.lstsq(basis, target, rcond=None)[0]
    v = (coef[1] + 2 * ramp @ coef[2:]) / PERIOD
    u = np.arange(n + 1) * STEP / PERIOD
    check = np.column_stack((np.ones(n + 1), u, u**2))
    observed = distance[-n - 1 :] - distance[-n - 1]
    if jumps is not None:
        # Reduce terminal derivative noise using the known last motor
        # edge and extrapolated curvature. No return path to training.
        extrapolated = coef[2:].sum() + 0.5 * PERIOD**2 * jumps[-1]
        check = np.vstack((check, [0.0, 0.0, 1.5]))
        observed = np.r_[observed, 1.5 * extrapolated]
    last = np.linalg.lstsq(check, observed, rcond=None)[0]
    return np.r_[v, (last[1] + 2 * u[1:] * last[2]) / PERIOD]


def resistance_fit(length, force, sigma, n, position_sigma, static, jumps):
    """Require a resolvable, positive velocity term and better training fit.

    A sparse historical recording lacks the interleaved accelerations. It
    can only support the original elastic model and its residual checks.
    """
    if n != round(PERIOD / STEP):
        return None
    train = slice(0, len(force) - n)
    measured = force[train]
    std = np.maximum(sigma[train], 0.12)
    elastic = np.column_stack((np.ones(len(length)), length - length[0]))
    simple = elastic[train] @ static - measured
    noise = max(0.2, np.median(std), position_sigma * max(1.0, abs(static[1])))
    if np.linalg.norm(simple) < 4 * noise:
        return None
    speed = rates(length, n, jumps if position_sigma >= 5e-5 else None)
    design = np.column_stack((elastic, speed))[train] / std[:, None]
    candidate, _, rank, _ = np.linalg.lstsq(design, measured / std, rcond=None)
    if rank != 3 or candidate[2] <= 0:
        return None
    cable = force[0] > 0

    def predict(params):
        return load_law(elastic @ params[:2], speed, params[2], cable=cable)

    def residual(params):
        return (predict(params)[train] - measured) / std

    fit = least_squares(residual, candidate, x_scale="jac", max_nfev=30)
    if not fit.success or np.linalg.matrix_rank(fit.jac) != 3:
        return None
    intercept, stiffness, damping = map(float, fit.x)
    predicted = predict(fit.x)
    error = abs(predicted[:-1] - force)
    uncertainty = np.linalg.norm(np.linalg.pinv(fit.jac), axis=1) * max(
        1.0, np.linalg.norm(fit.fun) / np.sqrt(len(measured) - 3)
    )
    if damping < max(5.0, 4 * uncertainty[2]) or np.linalg.norm(error[train]) > 0.75 * np.linalg.norm(
        simple
    ):
        return None
    return intercept, stiffness, damping, predicted, error, uncertainty


def update(
    current,
    original,
    mass,
    noise,
    previous_sigma,
    times,
    motion,
    unit,
    distance,
    detrend,
    split,
    direct=(),
):
    """Optimize only on the past samples. Leave one whole interval for checking."""
    if direct and (
        len(direct) < 4
        or direct[-1][0] != len(times) - 1
        or any(b[0] - a[0] != round(PERIOD / STEP) for a, b in zip(direct, direct[1:], strict=False))
        or not np.isfinite(direct).all()
        or any(i < 0 or std <= 0 for i, _, std in direct)
    ):
        return dict(updated=False, reason="incomplete_force")
    speed = rates(distance, len(times) - split)
    cable = original.kind == "cable"
    sign = 1 if cable else -1
    extension = distance - distance[0]

    def force(params):
        bias, k, d = params
        return load_law(bias + k * extension, speed, d, cable=cable)

    def error(params):
        net = force(params)[:, None] * unit
        for _ in range(2):
            net = cumulative_trapezoid(net, times, axis=0, initial=0)
        return motion + detrend(net) / mass

    def cost(params):
        residual = error(params)[:split].ravel() / noise
        if direct:
            f = force(params)
            return np.r_[residual, [(f[i] - measured) / std for i, measured, std in direct if i < split]]
        return residual

    k0 = current.stiffness_N_m
    start = np.array([(distance[0] - current.length_m) * k0, k0, current.damping_Ns_m])
    ls = least_squares(cost, start, x_scale="jac", max_nfev=14)
    if not ls.success or np.linalg.matrix_rank(ls.jac) != 3:
        return dict(updated=False, reason="weak_damping")
    residual = error(ls.x)
    train, check = (float(np.sqrt(np.mean(e**2))) for e in (residual[:split], residual[split:]))
    uncertainty = np.linalg.norm(np.linalg.pinv(ls.jac), axis=1) * max(1.0, train / noise)
    bias, k, d = map(float, ls.x)
    sigma = float(uncertainty[1])
    extra = {}
    if direct:
        applied = force(ls.x)
        if max(abs(applied[i] - measured) / std for i, measured, std in direct) > 4:
            return dict(updated=False, reason="force_mismatch")
        extra.update(
            measured_intervals=len(direct),
            check_force_error_N=abs(float(applied[-1]) - direct[-1][1]),
            check_force_sigma_N=direct[-1][2],
        )
    if (
        not 10 <= k <= 1e5
        or not 0.5 <= k / original.stiffness_N_m <= 2.0
        or not 0 < d <= 10000
        or not 0.5 <= d / original.damping_Ns_m <= 2.0
        or sigma >= min(0.12 * k, previous_sigma)
        or uncertainty[2] > 0.25 * d
        or max(train, check) > 4 * noise
        or min(sign * force(ls.x)) <= 0
    ):
        return dict(updated=False, reason="uncertain_damping")
    rest = distance[0] - bias / k
    if not 1 <= rest <= 50 or min(sign * (distance - rest)) <= 0:
        return dict(updated=False, reason="unsupported_length")
    return dict(
        updated=True,
        stiffness_N_m=k,
        damping_Ns_m=d,
        length_m=float(rest),
        optical_sigma_N_m=sigma,
        optical_sigma_Ns_m=float(uncertainty[2]),
        fit_rms_m=train,
        check_rms_m=check,
        **extra,
    )
