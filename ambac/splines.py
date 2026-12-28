"""C²-closing motion basis shared by training, planning and MuJoCo."""

import numpy as np
from scipy.interpolate import BSpline

N = 21
DEGREE = 5
KNOTS = np.r_[np.zeros(DEGREE), np.linspace(0, 1, N - DEGREE + 1), np.ones(DEGREE)]
MODEL = BSpline(KNOTS, np.eye(N), DEGREE)


def basis(u):
    return np.stack([MODEL(u, nu=k) for k in range(3)])


def path(controls, u, cycles, duration):
    spline = BSpline(KNOTS, np.asarray(controls).reshape(N, 2), DEGREE)
    phase = u * cycles % 1
    return np.stack([spline(phase, nu=k) * (cycles / duration) ** k for k in range(3)])


def limits(platform, hybrid=False):
    if hybrid:
        return np.deg2rad([36.7, 58.0])
    return np.deg2rad([73.0, -130.0] if platform else [73.0, 58.0])


def decode(logits, platform, xp=np, hybrid=False):
    """Constrain the control polygon. First/last three points are zero."""
    x, y = logits[..., 0], logits[..., 1]
    if not platform:
        x = (x - xp.flip(x, [-1])) / 2
        y = (y + xp.flip(y, [-1])) / 2
    b, g = map(float, limits(platform, hybrid))
    raw = xp.stack([b * xp.tanh(x), g / (1 + xp.exp(-y))], -1)
    zeros = xp.zeros_like(raw[..., :3, :])
    return xp.concatenate([zeros, raw, zeros], -2)
