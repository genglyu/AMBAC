"""NumPy-only inference, calibration and time scaling of learned motions."""

from pathlib import Path

import numpy as np
from scipy.integrate import simpson
from scipy.optimize import brentq

from . import reduced, splines
from .dynamics import MAX_RATE, Plan

MODELS = Path(__file__).resolve().parents[1] / "models"


def proposal(goal, platform, directory=MODELS, *, hybrid=False):
    """Evaluate the local policy. Reverse the path for the opposite turn."""
    name = "hybrid" if hybrid else ("platform" if platform else "humanoid")
    if not 3 <= abs(goal) <= (15 if platform else 20):
        raise ValueError("Policy range is 3–15° for the platform, 3–20° for the humanoid")
    with np.load(directory / f"{name}.npz", allow_pickle=False) as params:
        x = np.array([(abs(goal) - 10) / 10])
        for i in range(3):
            x = params[f"w{i}"] @ x + params[f"b{i}"]
            if i < 2:
                x = np.tanh(x)
    poly = splines.decode(x.reshape(-1, 2), platform, hybrid=hybrid)
    return poly if goal > 0 else poly[::-1].copy()


def evaluate(m, poly, samples=2001):
    u = np.linspace(0, 1, samples)
    values = splines.path(poly, u, 1, 1)
    fn = reduced.platform if m.nu == 2 else reduced.humanoid
    w, tau = fn(m, *values)
    yaw = np.rad2deg(simpson(w, x=u))
    return yaw, np.abs(tau).max(), np.abs(values[1]).max()


def calibrate(m, poly, goal):
    """Close the last small error with a scalar shoulder-amplitude search."""

    def residual(scale):
        return evaluate(m, poly * [scale, 1], 1001)[0] - goal

    maximum = np.deg2rad(74.5) / np.abs(poly[:, 0]).max()
    scale = brentq(residual, 0, maximum, xtol=1e-11)
    return poly * [scale, 1]


def timed_plan(m, poly, name, rate_limit=MAX_RATE, cycles=1, duration=None):
    _, torque, speed = evaluate(m, poly, 4001)
    time = max(np.sqrt(torque / m.actuator_ctrlrange[:, 1].min()), speed / rate_limit)
    if duration is None:
        duration = float(np.ceil(1000 * time * 1.002) / 1000 * cycles)
    q = splines.path(poly, np.linspace(0, 1, 2001), 1, 1)[0]
    b, g = np.rad2deg(np.abs(q).max(axis=0))
    return Plan(
        name,
        duration,
        float(b),
        float(g),
        motion="platform" if m.nu == 2 else "yaw",
        controls=tuple(map(float, poly.ravel())),
        cycles=cycles,
    )


def assist(
    m, goal, poly, name, mount="wrist", duration=None, duty=0.5, rate_limit=MAX_RATE, samples=8001
):
    """Turn a symmetric learned path into a force-calibrated hybrid plan."""
    u = np.linspace(0, 1, samples)
    q, v, acc = splines.path(poly, u, 1, 1)
    if not (np.allclose(q[:, 0], -q[::-1, 0]) and np.allclose(q[:, 1], q[::-1, 1])):
        raise ValueError("Thrust calibration needs symmetric humanoid motions")
    _, tau, scale = reduced.humanoid(m, q, v, acc, goal=goal, mount=mount, duty=duty)
    from .dynamics import MAX_THRUST

    time = max(
        np.sqrt(np.abs(tau).max() / m.actuator_ctrlrange[:, 1].min()),
        np.abs(v).max() / rate_limit,
        np.sqrt(abs(scale) / MAX_THRUST),
    )
    if duration is None:
        duration = float(np.ceil(1000 * time * 1.002) / 1000)
    elif duration < time:
        raise ValueError(f"Time too short, need {time:.5f}s")
    b, g = np.rad2deg(np.abs(q).max(axis=0))
    return Plan(
        name,
        duration,
        float(b),
        float(g),
        mount,
        float(scale / duration**2),
        duty=duty,
        controls=tuple(map(float, poly.ravel())),
    )
