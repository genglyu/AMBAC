"""Second, static Ball dressing, using the side elevation rather than a stowed claw.

Inputs are measured, labelled triangles. Fit the spherical body first. The arm
brackets and cannon are explicit design estimates, not extra official dimensions.
"""

import numpy as np
from scipy.optimize import brentq


def ramp(s):
    a = np.clip(s, 0.0, 1.0)
    return a * a * (3.0 - 2.0 * a)


def cap(ring):
    """Close a planar 24-sided ring. Left and right parts get opposite winding."""
    center = ring.mean(axis=0)
    pts = ring - center
    a = ring[np.argsort(np.arctan2(pts[:, 2], pts[:, 1]))]
    return np.stack([np.broadcast_to(center, a.shape), a, np.roll(a, -1, axis=0)], axis=1)


def shaft(a, b, r):
    axis = (b - a) / np.linalg.norm(b - a)
    u = np.cross(axis, [0, 1, 0])
    u /= np.linalg.norm(u)
    v = np.cross(axis, u)
    theta = np.arange(18)[:, None] * (2 * np.pi / 18)
    rim = r * (u * np.cos(theta) + v * np.sin(theta))
    x, y = a + rim, b + rim
    xx, yy = np.roll(x, -1, axis=0), np.roll(y, -1, axis=0)
    return np.concatenate(
        [
            np.stack(w, axis=1)
            for w in [
                (x, xx, y),
                (xx, yy, y),
                (xx, x, np.broadcast_to(a, x.shape)),
                (y, yy, np.broadcast_to(b, x.shape)),
            ]
        ]
    )


def adjust(info, parts, colors, swatch, radius):
    """Fit measured scale and pivot targets from the 427-pixel elevation."""
    scale = 5.94 / (2 * radius)
    original = info["pivots_m"]
    anchors = {"hull": [0.0, 0.0, 0.0]}
    fitted = {}
    geom = parts["hull"]
    x, y, z = np.moveaxis(geom, -1, 0)
    base = geom * scale
    # Keep the upper cradle connected to the receiver. Fit the barrel in
    # pitch and length to the two extreme silhouette marks of the drawing.
    pivot = np.array([0, 0, 6.60])
    center = np.array([0, 0, 4.35])
    near = geom - pivot

    def cannon(theta):
        c, s = np.cos(theta), np.sin(theta)
        # Forward muzzle extends to x ~= 10.77 m. The aft receiver keeps
        # the shell scale. Split the extension after the front collar.
        arm = near[..., 0] * scale
        extra = np.maximum(x - 2, 0)
        forward = 10.77 + near[..., 2] * scale * s - arm * c
        beyond = x > 10
        gain = np.min(forward[beyond] / (extra[beyond] * c))
        arm = arm + extra * gain
        tip = (
            np.stack(
                [arm * c - near[..., 2] * scale * s, y * scale, arm * s + near[..., 2] * scale * c],
                axis=-1,
            )
            + center
        )
        return base + (tip - base) * ramp((z - 4.22) / 0.92)[..., None]

    theta = brentq(lambda a: cannon(a)[..., 2].max() - 6.59, 0.0, 0.3)
    shell = cannon(theta)
    fitted["hull"] = shell
    records = {}
    for side, sign in (("l", 1), ("r", -1)):
        upper = "upper_" + side
        fore = "fore_" + side
        a = np.asarray(original[upper])
        origin = np.array([2.25, sign * 2.31, -2.94])
        anchors[upper] = anchors["pitch_bearing_" + side] = origin.tolist()
        # Use the same displacement for all shared collar vertices. Only
        # dress the protruding attachment, keeping the main sphere unchanged.
        mask = ramp((x - 1.92) / 1.25) * ramp((sign * y - 1.35) / 0.93) * ramp((-z - 1.50) / 0.92)
        mask *= ramp((np.linalg.norm(geom, axis=-1) - radius - 0.002) / 0.55)
        shell += mask[..., None] * (origin - a * scale)
        t = parts[upper]
        tx, _, tz = t.mean(axis=1).T
        separate = (tx < 7.6) & (tz < -3.60)
        ring = np.array(
            sorted(
                set(map(tuple, t[separate].reshape(-1, 3)))
                & set(map(tuple, t[~separate].reshape(-1, 3)))
            )
        )
        if ring.shape != (24, 3):
            raise ValueError("Missing folded wrist interface")
        lid = cap(ring)

        def beam(v, a=a, origin=origin):
            u = v - a
            res = origin + scale * u
            s = u[..., 0] / (8.35 - a[0])
            res[..., 0] += s * (3.75 - (8.35 - a[0]) * scale)
            res[..., 2] -= 0.63 * s
            return res

        arm = beam(t[~separate])
        proximal = beam(np.asarray(original[fore]))
        anchors[fore] = proximal.tolist()
        # Extend the existing upper wrist to the upper pincer tip.
        v = parts[fore]
        top = beam(v)
        fraction = ramp((v[..., 0] - 8.78) / 3.7)
        top[..., 0] += fraction * (10.65 - top[..., 0].max())
        top[..., 2] += fraction * (0.97 - top[..., 2].max())
        # The two jaws of the printing mesh were folded together. Rotate
        # the short strut forward. Its distal cutoff is set by total height.
        hinge = np.array([6.62, proximal[1], -4.30])
        seat = beam(ring.mean(0))
        link = shaft(seat + [-0.035, 0, 0], hinge + [0.035, 0, 0], 0.262)

        def rotate(v, phi, ring=ring, hinge=hinge):
            u = v - ring.mean(0)
            s, c = np.sin(phi), np.cos(phi)
            along = -(u[..., 0] * 0.999 + u[..., 2] * 0.047) * 0.92
            norm = (u[..., 0] * 0.047 - u[..., 2] * 0.999) * scale
            return hinge + np.stack(
                [along * c + norm * s, u[..., 1] * scale, -along * s + norm * c], axis=-1
            )

        phi = brentq(lambda b, segment=t[separate]: rotate(segment, b)[..., 2].min() + 6.21, 0.1, 1.32)
        bottom = rotate(t[separate], phi)
        # Bottom's open end was the forward end in the source. The seat
        # faces backwards, so its cap has the opposite orientation.
        fitted[upper] = np.concatenate([arm, beam(lid[:, ::-1])])
        fitted[fore] = np.concatenate([top, bottom, rotate(lid, phi), link])
        colors[fore] = np.r_[
            colors[fore],
            colors[upper][separate],
            np.full(len(lid), swatch["frame"]),
            np.full(len(link), swatch["steel"]),
        ]
        colors[upper] = np.r_[colors[upper][~separate], np.full(len(lid), swatch["frame"])]
        records[side] = dict(
            lower_jaw_deg=np.rad2deg(phi),
            upper_end_m=proximal.tolist(),
            lower_hinge_m=hinge.tolist(),
            lower_ring=len(ring),
        )
    for bell in info["visual_bells"].values():
        bell["position_m"] = (np.array(bell["position_m"]) * scale).tolist()
        bell["outer_radius_m"] *= scale
        bell["max_plane_residual_m"] *= scale
        if "axis_assumption" not in bell:
            bell["axis_assumption"] = "Nominal source tilt, preserved on static dressing."
    vertices = np.concatenate(list(fitted.values())).reshape(-1, 3)
    size = np.ptp(vertices, axis=0)
    if abs(size[2] - 12.8) > 0.00001:
        raise ArithmeticError(size)
    # Original parallels of the sphere, excluding seams and attachments.
    source, index = np.unique(geom.reshape(-1, 3), axis=0, return_index=True)
    levels = np.sin(np.deg2rad(np.arange(-30, 75, 15)))
    parallels = (abs(np.linalg.norm(source, axis=1) - radius) < 0.0006) & (
        abs(source[:, 2, None] / radius - levels).min(1) < 0.0001
    )
    sample_r = np.linalg.norm(shell.reshape(-1, 3)[index[parallels]], axis=1)
    error = float(abs(sample_r - 2.97).max())
    if len(sample_r) != 130 or error > 0.0005:
        raise ValueError("Arm fitting moved the spherical datum")
    info.update(
        extent_m=size.tolist(),
        bounds_m=[vertices.min(0).tolist(), vertices.max(0).tolist()],
        input_visible_triangles=len(vertices) // 3,
        pivots_m=anchors,
        fit="Estimated reference assembly from Bandai MG Ver.Ka, p.17. Both hands open. Not a second vehicle.",
        drawing="https://manual.bandai-hobby.net/pdf/531.pdf#page=9",
        registration=dict(
            shell_samples=len(sample_r),
            max_radial_error_m=error,
            original_shell_diameter_m=2 * radius,
            assumed_shell_diameter_m=5.94,
            body_scale=scale,
            cannon_deg=np.rad2deg(theta),
            arms=records,
            original_visible_triangles=info["input_visible_triangles"],
            added_faces=len(vertices) // 3 - info["input_visible_triangles"],
            target_m=dict(top=6.59, bottom=-6.21, shoulder=[2.25, 2.31, -2.94], muzzle_x=10.77),
        ),
    )
    return info, fitted, colors
