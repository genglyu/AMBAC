"""Free-flight joint drive model for the installed machines.

Keep geometry, position stops and propulsion from the installed model.
There are no momentum wheels in this model. SI throughout. No electrical
loss or power returned by braking.
"""

from __future__ import annotations

import numpy as np

RAMP = np.deg2rad(5.0)


def budget(generator_kw: float) -> dict:
    watts = 1000 * float(generator_kw)
    if not np.isfinite(watts) or watts <= 0:
        raise ValueError("Need a positive generator rating")
    return dict(generator_W=watts, combined_W=0.8 * watts, joint_W=0.5 * watts, ramp_rad=float(RAMP))


def envelope(rig, inertia, excursion):
    """Single-axis reference with all other joints held and the base floating.

    The first 5 degrees at constant torque reach rated power. Thereafter
    v**3 grows by 3*P/I per radian. Reserve half a stroke for braking.
    """
    inertia = np.asarray(inertia)
    distance = np.asarray(excursion) / 2
    if not (
        np.all(np.isfinite(inertia) & (inertia > 0)) and np.all(np.isfinite(distance) & (distance > 0))
    ):
        raise ValueError("Need positive inertia and stroke")
    ramp = np.minimum(distance, rig["ramp_rad"])
    ratio = rig["joint_W"] / inertia
    base = np.cbrt(2 * ramp * ratio)
    return dict(
        speed=np.cbrt((3 * distance - ramp) * ratio),
        acceleration=ratio / base,
        start_torque=rig["joint_W"] / base,
    )


def joint_inertia(matrix):
    """Diagonal of the Schur complement with the six root axes eliminated."""
    return np.diag(matrix[6:, 6:] - matrix[6:, :6] @ np.linalg.solve(matrix[:6, :6], matrix[:6, 6:]))


def usage(rig, effort, before, after):
    """Stepwise bound at both ends of a constant-torque drive command."""
    power = np.maximum(0.0, np.maximum(effort * np.asarray(before), effort * np.asarray(after)))
    return power, np.maximum(power.max(axis=-1) / rig["joint_W"], power.sum(axis=-1) / rig["combined_W"])
