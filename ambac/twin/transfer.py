"""MS-06 and RX-78 weapon exchange on the surveyed shoulder, elbow and palm.

Angles below are waypoints fitted to the supplied meshes. They are a
kinematic proposal for the two clips, not additional powered URDF axes.
An unloaded wrist turn joins the two motions while both weapons are docked.
Reverse time for the opposite exchange. All times are integral 120 Hz ticks.
"""

import numpy as np
from scipy.optimize import root
from scipy.spatial.transform import Rotation

from .common import fk
from .installed import published
from .shoulder import CARRY

HZ = 120
# Conservative motion envelopes for stowed weapons. These are planning
# constraints fitted to the surfaces, separate from the URDF joint stops.
# MS-06 hip pitch >= a * knee angle + b, both angles in degrees.
HIP_PLANES = [[0.52, -5.4], [0.79, -15.0]]
# Keep the left arm forward and outboard of the stowed RX rifle. A rear
# stroke is possible once the shield is swung farther outboard.
BELT_LIMITS = dict(pitch_min=-12, out_min=28, release_out=47, hip_min=2)
HILT_ROLL = 138
BELT = [-65.026208, 12.655681, -32.623161, 53.944949, -186.964977, 55.415162, -86.473943]
REACH = [
    BELT,
    [-38.98327, 33.10745, -15.22603, 45.59904, -130.618, -11.34393, -79.49516],
    [-2.98505, 34.22549, -16.65193, 76.5859, -166.11339, -1.06414, -60.23473],
    [31.24757, 28.95808, -22.28034, 88.90953, -152.05357, -7.17868, -84.13255],
    [88.21341, 33.8805, -24.93933, 114.71179, -90.53667, -49.40724, -115.50814],
]
SWING = [59.05859, 24.32831, -11.70163, 82.54448, -5.79964, -24.43884, -129.81935]

# Four arm angles followed by body-frame ZYX angles of the mesh at
# the grip. The original axe registration already includes its 90° roll.
SHELF = [-46.4896, 13.1714, 38.0874, 18.3347, -122.7514, 59.9446, 105.2525]
CLIP = [-55.47, 9.8, -7.32, 49.16, 0, 90, 90]
TUBE = [
    [*CARRY, 0, 0, 0],
    [34.2558, 22.9682, -6.4319, 44.6405, 68.3744, 42.8798, 79.5072],
    [10.289, 21.5353, 16.9747, 16.1018, 24.1907, -8.4505, 137.5969],
    SHELF,
]
DRAW = [
    CLIP,
    [-51.67103, 12.49234, -13.04283, 32.39041, -61.46393, 70.49614, 16.90168],
    [-51.56937, 13.67912, -12.42335, 33.38918, -63.09891, 66.21191, 15.83934],
    [-45.65663, 13.94887, -3.56103, 54.81743, -46.03348, -2.48771, -11.41903],
    [-41.6116, 13.4164, -0.82815, 47.96931, -58.30293, -44.33919, 30.34884],
    [-36.24733, 14.05899, 2.76633, 44.43066, -62.1136, -44.74977, 40.95699],
    [-11.29806, 17.7361, 30.85971, 24.33337, -12.18898, -58.72316, 68.06669],
]


def curve(poses, steps, windows):
    """Blend the straight segments with constant acceleration on each ramp."""
    xs = np.deg2rad(poses)
    knots = np.cumsum([windows[0] // 2, *steps])
    width = np.array(windows)
    if np.any(width % 2) or np.any(width[1:] + width[:-1] > 2 * np.array(steps)):
        raise ValueError("Overlapping or off-grid speed ramps")
    slopes = np.diff(xs, axis=0) * HZ / np.array(steps)[:, None]
    zero = np.zeros_like(slopes[0])
    changes = np.diff(np.vstack([zero, slopes, zero]), axis=0)
    # Saving just the ramp endpoints allows exact sampling at half steps.
    tick = np.unique(np.r_[knots - width // 2, knots + width // 2])
    elapsed = tick[:, None] - knots
    u = np.clip(0.5 + elapsed / width, 0, 1)
    integral = (0.5 * u**2 * width + np.maximum(0, elapsed - width / 2)) / HZ
    angles = xs[0] + integral @ changes
    velocity = u @ changes
    angles[-1] = xs[-1]
    velocity[-1] = 0
    return dict(
        ticks=int(tick[-1]), samples=tick.tolist(), angles=angles.tolist(), rates=velocity.tolist()
    )


def draw_saber(arm, center, lever, post, ready):
    """Follow the mirrored post out of its socket before the forward swing."""
    pivot = np.array(post["rack_m"])
    axis = np.array(post["rack_axis"])
    angles = Rotation.from_matrix(axis).as_euler("ZYX", degrees=True)
    steps = [11, *([4] * 12), 11]
    lift = []
    seed = [28, -9, 124]
    # Fix the shoulder pitch and solve the other three joints against
    # the measured grip point, with a constant orientation in the socket.
    for u in np.cumsum([0, *steps]) / sum(steps):
        goal = pivot + axis[:, 0] * (u * post["survey"]["draw_m"])

        def residual(y, goal=goal):
            elbow, fore = arm([128, *y])
            return elbow + fore @ center + axis @ lever - goal

        seed = root(residual, seed, tol=1e-10).x
        if np.linalg.norm(residual(seed)) > 1e-8:
            raise ValueError("Right hand cannot reach measured saber grip")
        lift.append([128, *seed, *angles])
    slide = curve(lift, steps, [18, *([4] * 13), 18])
    swing = curve([lift[-1], SWING, ready], [110, 106], [38, 40, 38])
    # The pull ends at rest. Keep the same grip through the transition.
    draw = dict(
        ticks=slide["ticks"] + swing["ticks"],
        samples=slide["samples"] + [slide["ticks"] + t for t in swing["samples"][1:]],
        angles=slide["angles"] + swing["angles"][1:],
        rates=slide["rates"] + swing["rates"][1:],
        pull_ticks=slide["ticks"],
    )
    return [
        curve([ready, BELT], [151], [26, 26]),
        curve([*REACH, lift[0]], [51, 60, 56, 92, 64], [38, 44, 46, 52, 40, 36]),
        draw,
    ]


def draw_axe(palm, end):

    wrist = Rotation.from_euler("ZYX", SHELF[4:], degrees=True) * palm
    reach = [
        [*SHELF[:4], *wrist.as_euler("ZYX", degrees=True)],
        [*CLIP[:4], 210, 90, -60],  # same as the clip, without an Euler wrap
    ]
    return [
        # With the full launcher inertia, the previous 66-tick swing
        # exceeded 488 kW at the shoulder. Keep the measured rack and
        # grip poses, stretch the loaded lift and its acceleration ramps.
        curve(TUBE, [75, 64, 110], [46, 38, 32, 40]),
        curve(reach, [104], [40, 40]),
        curve([*DRAW, end], [65, 22, 66, 49, 33, 68, 68], [38, 22, 22, 38, 32, 34, 62, 42]),
    ]


def program(key, reg, post=None):
    p = published(key)
    center = np.array(reg["wrist_m"])
    lever = np.subtract(reg["anchor_m"], center)

    def arm(joints):
        return fk(p.joints[4:8], np.deg2rad(joints))["fore_r"]

    def rack(target, adjustment=None):
        if adjustment is None:
            adjustment = Rotation.identity()
        elbow, fore = arm(target[:4])
        rot = Rotation.from_euler("ZYX", target[4:], degrees=True)
        point = elbow + fore @ center + (rot * adjustment).apply(lever)
        return point.tolist(), rot.as_matrix().tolist()

    ready = p.pose[4:8]
    forearm = Rotation.from_matrix(arm(ready)[1])
    end = [*ready, *forearm.as_euler("ZYX", degrees=True)]
    if key == "zaku":
        palm = Rotation.from_euler("y", -90, degrees=True)
        seats = {"launcher": rack(SHELF, palm), "axe": rack(CLIP)}
        phases = draw_axe(palm, end)
    else:
        seats = {"rifle": rack(BELT)}
        phases = draw_saber(arm, center, lever, post, end)
    limits = np.deg2rad([j.limits for j in p.joints[4:8]]).T
    for phase in phases:
        angles = np.array(phase["angles"])[:, :4]
        if (angles < limits[0]).any() or (angles > limits[1]).any():
            raise ValueError("Exchange exceeds surveyed joint stops")
    envelope = dict(hip=HIP_PLANES) if key == "zaku" else dict(left=BELT_LIMITS)
    return seats, dict(
        hz=HZ,
        ticks=sum(a["ticks"] for a in phases),
        limits=limits.tolist(),
        phases=phases,
        envelope=envelope,
    )
