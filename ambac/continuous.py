"""Continuous periodic shape loops with a smooth run-up and run-down."""

import numpy as np

HARMONICS = 5


def clock(u, ramp):
    """Normalized time reparameterization, with cosine ramps at both ends."""
    f = np.minimum(u, 1 - u)
    x = np.minimum(f / ramp, 1) * np.pi
    position = np.where(f < ramp, 0.5 * (f - ramp * np.sin(x) / np.pi), f - ramp / 2)
    phase = np.where(u <= 0.5, position / (1 - ramp), 1 - position / (1 - ramp))
    speed = 0.5 * (1 - np.cos(x)) / (1 - ramp)
    acc = np.pi / (2 * ramp * (1 - ramp)) * np.sin(x) * np.sign(0.5 - u)
    return phase, speed, acc


def basis(u, cycles, seconds, ramp):
    if ramp == 0:  # single-period geometric phase, independent of timing
        phase, speed, acc = u, np.ones_like(u), np.zeros_like(u)
    else:
        phase, speed, acc = clock(u, ramp)
    k = 2 * np.pi * cycles * np.arange(1, HARMONICS + 1)
    theta = phase[..., None] * k
    v, a = speed[..., None] * k / seconds, acc[..., None] * k / seconds**2
    c, s = np.cos(theta), np.sin(theta)
    b = np.stack([s, c * v, -s * v * v + c * a])
    g = np.stack([1 - c, s * v, c * v * v + s * a])
    return np.stack([b, g], -2)


def path(plan, u):
    coeff = np.asarray(plan.fourier).reshape(2, HARMONICS)
    values = (basis(u, plan.cycles, plan.duration, plan.ramp) * coeff).sum(-1)
    b, g = values[..., 0], values[..., 1]
    zero = np.zeros_like(b)
    return np.stack([b, -b, zero, g, zero, g], axis=-1)
