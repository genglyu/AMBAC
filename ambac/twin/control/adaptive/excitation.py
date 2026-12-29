"""Causal probe design on the nominal kinematics and measured radial drift."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .body import MAX_SHIFT_M, PERIOD, STEP, Sample

NPROBE = 6
# Conservative design gain in N s/m, independent of the simulated load.
# It limits additional unloading speed and does not certify contact.
UNLOADING_GAIN = 3000.0
SPACED = (1.0, 0.0, -1.0, 0.0)
PROFILES = ("standard", "observe", "vary")


def check_profile(name, fixed):
    if name not in PROFILES or (fixed and name != "standard"):
        raise ValueError("Use a single calibrated probe profile")


def review_required(excitation):
    return excitation is not None and (
        "projected_sigma_N_m" in excitation or "check_speed" in excitation
    )


@dataclass(frozen=True)
class Excitation:
    torque: np.ndarray
    record: dict


def probes(nominal):
    """Zero net commanded impulse in each nominal channel, with distinct spatial patterns."""
    m = nominal.m
    mat, _ = nominal.dynamics(Sample.read(nominal.d))
    mobility = np.linalg.inv(mat)[6:, 6:]
    rng = np.random.default_rng(20261229)
    table = rng.uniform(-1, 1, (NPROBE, m.nu))
    table -= table.mean(axis=0)
    table *= nominal.effort * 0.008
    max_rate = np.max(abs(np.cumsum(table, axis=0) @ mobility.T) * PERIOD / nominal.speed)
    return table / max(1, max_rate / 0.035)


def range_trend(distance):
    """Estimate speed at the start and the acceleration over two past intervals."""
    t = np.arange(len(distance)) * STEP
    basis = np.column_stack((np.ones(len(t)), t, t**2))
    _, rate, quadratic = np.linalg.lstsq(basis, distance - distance[0], rcond=None)[0]
    return float(rate), float(2 * quadratic)


def loading_profile(rate, drift, radial, force_sigma, preload):
    """Compare slope precision on five-pulse histories, with no sixth-pulse data.

    Model the observed drift as constant acceleration. Superimpose each
    candidate motor response and regress range on a constant and speed.
    Only the part of range orthogonal to both can distinguish stiffness
    from preload and damping. This local linear score helps choose a probe.
    The nonlinear response must still pass a separate measurement check.
    """
    ticks = np.arange((NPROBE - 1) * round(PERIOD / STEP)) * STEP
    length0 = (0.5 * drift * ticks + rate) * ticks
    velocity0 = drift * ticks + rate
    # One column per constant-acceleration pulse in the training window.
    age = np.maximum(ticks[:, None] - PERIOD * np.arange(2, NPROBE - 1), 0.0)
    tail = np.maximum(age - PERIOD, 0.0)

    def uncertainty(shape):
        velocity = velocity0 + radial * ((age - tail) @ shape[:3])
        length = length0 + 0.5 * radial * ((age**2 - tail**2) @ shape[:3])
        velocity -= velocity.mean()
        length -= length.mean()
        slope = (length @ velocity) / max(1e-14, velocity @ velocity)
        return float(force_sigma / max(1e-8, np.linalg.norm(length - velocity * slope)))

    best = SPACED
    scores = [uncertainty(best)]
    # Use the inexpensive pulse unless the projected two-sigma force error
    # across the local update envelope exceeds 10 percent of observed load.
    if 2 * scores[0] * MAX_SHIFT_M > 0.10 * preload:
        for brake in (0.25, 0.5, 0.75, 1.0):
            choice = (1.0, -brake, -1.0, brake)
            sigma = uncertainty(choice)
            if sigma < min(scores):
                best = choice
            scores.append(sigma)
    return best, scores


def excite_contact(nominal, history, acceleration, noise, *, profile="standard"):
    """Choose four balanced increments using only the first two intervals.

    The nominal Jacobian predicts which combination changes hand distance.
    If the initial trend is unresolved, use the IMU projection. Under high
    noise reinforce the expected passive motion away from a loaded spring.
    """
    sigma = noise.get("accel_m_s2", 0.0)
    noisy = sigma >= 1e-4
    first, last = history[0], history[-1]
    if (
        abs(last.t - 2 * PERIOD) > 1e-9
        or any(p.target is None or p.tip is None for p in history)
        or np.linalg.norm(acceleration) <= max(1e-5, 8 * sigma)
    ):
        return None
    distance = np.array([np.linalg.norm(p.target - p.tip) for p in history])
    # A large change of range need not reveal separate stiffness and
    # damping. Vary speed on the observed line even at modest IMU noise.
    moving = np.ptp(distance) >= 0.012 and not noisy
    if distance.min() < 0.05 or (moving and (sigma == 0 or profile == "standard")):
        return None
    if moving and profile == "observe":
        return Excitation(np.zeros((NPROBE - 2, nominal.n)), dict(check_speed=True))
    m = nominal.m
    wrist = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "fore_r")
    if wrist < 0:
        return None
    rotation = Rotation.from_quat(first.attitude, scalar_first=True).inv()
    axis = rotation.apply(first.target - first.tip) / distance[0]
    point = rotation.apply(first.tip - first.base)
    J = np.empty((3, m.nv))
    M, _ = nominal.dynamics(Sample.read(nominal.d))
    mj.mj_jac(m, nominal.d, J, None, point, wrist)
    gain = np.linalg.solve(M, J.T @ axis)
    leverage = np.linalg.norm(gain[:3])
    projection = float(acceleration @ gain[:3])
    if leverage < 1e-8 or abs(projection) < max(1e-5, 6 * sigma) * leverage:
        return None
    direction = gain[6:] * nominal.effort**2
    authority = gain[6:] @ direction
    if authority < 1e-10:
        return None
    # Every noisy waveform has zero impulse, peak coefficient one and
    # peak absolute cumulative coefficient one. Compute limits just once.
    if noisy:
        shape, peak_accel, torque_cap, rate_cap = SPACED, 20.0, 0.10, 0.14
    elif moving:
        shape, peak_accel, torque_cap, rate_cap = SPACED, 2.0, 0.025, 0.06
    else:
        shape, peak_accel, torque_cap, rate_cap = (1, 1, -1, -1), 4.0, 0.025, 0.06
    trend = distance[-1] - distance[0]
    reliable = abs(trend) > max(0.0005, 6 * noise.get("position_m", 0.0))
    sense = np.sign(trend if reliable else (-projection if noisy else projection))
    preload = abs(projection) / leverage**2
    limits = {}
    if noisy or moving:
        initial, drift = range_trend(distance)
        if sense * projection < 0:
            # Budget only the added unloading speed beyond the measured
            # increase so far. Initial radial speed is already in preload.
            increase = max(0.0, drift * 2 * PERIOD * sense)
            budget = max(0.0, preload / UNLOADING_GAIN - increase)
            peak_accel = min(peak_accel, budget / PERIOD)
            limits.update(unloading_budget_m_s=float(budget))
    u = -sense * peak_accel * direction / authority
    duration = PERIOD * max(np.cumsum(shape))
    rate = duration * np.linalg.solve(M, np.r_[np.zeros(6), u])[6:]
    scale = max(
        1.0, np.max(abs(u) / nominal.effort) / torque_cap, np.max(abs(rate) / nominal.speed) / rate_cap
    )
    radial = float(sense * peak_accel / scale)
    if noisy or moving:
        shape, scores = loading_profile(initial, drift, radial, sigma / leverage, preload)
        limits.update(projected_sigma_N_m=scores, range_accel_m_s2=drift)
    if moving:
        limits.update(check_speed=True)
    return Excitation(
        np.asarray(shape)[:, None] * (u / scale),
        dict(
            shape=list(shape),
            preload_N=float(preload),
            pulse_accel_m_s2=radial,
            **limits,
        ),
    )
