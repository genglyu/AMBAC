"""Clearance and winding checks in moving frames for two separate umbilicals.

A chord-only intersection test can miss a braid. Require sustained
separation in a carrier-fixed pair of lanes, and track relative turning of
the ends as well as the cable's angular travel at each opening.
"""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from .common import D2R, unit


def norm(x):
    return np.linalg.norm(x, axis=-1)


def dot(x, y):
    return np.einsum("...i,...i->...", x, y)


def segment_gap(a, b, c, d):
    """True 3-D separation of finite segments, including parallel/point cases."""
    u, v, w = b - a, d - c, a - c
    A, C = dot(u, u), dot(v, v)
    # The minimum on the rectangle is on an edge or at the unconstrained
    # minimizer. Use cross products to avoid subtracting A*C-B**2.
    normal = np.cross(u, v)
    det = dot(normal, normal)
    den = np.maximum(det, 1.0e-100)
    s = dot(np.cross(v, w), normal) / den
    t = dot(np.cross(u, w), normal) / den
    interior = (det > 0) & (s >= 0.0) & (s <= 1.0) & (t >= 0.0) & (t <= 1.0)

    def edge(x, l, length):
        projection = np.clip(dot(x, l) / np.maximum(length, 1.0e-100), 0.0, 1.0)
        return norm(x - projection[..., None] * l)

    return np.minimum.reduce(
        [
            edge(w, v, C),
            edge(w + u, v, C),
            edge(-w, u, A),
            edge(v - w, u, A),
            np.where(interior, norm(w + s[..., None] * u - t[..., None] * v), np.inf),
        ]
    )


def slack_bound(start, end, length):
    """Largest ellipsoid minor radius during each interpolated interval.

    Assume linearly interpolated endpoints in the frame being checked,
    and linearly interpolated paid length. L² - |end-start|² is a
    quadratic, whose interior maximum may exceed *both* endpoint values.
    """
    d = end - start
    l = np.diff(length)
    step = np.diff(d, axis=0)
    a = l * l - dot(step, step)
    b = 2 * (l * length[:-1] - dot(step, d[:-1]))
    c = length**2 - dot(d, d)
    best = np.maximum(c[:-1], c[1:])
    interior = (a < 0) & (b >= 0) & (b <= -2 * a)
    best[interior] = c[:-1][interior] - 0.25 * b[interior] ** 2 / a[interior]
    return 0.5 * np.sqrt(np.maximum(best, 0.0))


def margin_bound(a, b, c, d, ra, rb):
    """Lipschitz lower bound from the nearer endpoint of each time step."""
    distance = segment_gap(a, b, c, d)

    def change(start, end):
        return np.maximum(norm(np.diff(start, axis=0)), norm(np.diff(end, axis=0)))

    movement = 0.5 * (change(a, b) + change(c, d))
    return np.minimum(distance[1:], distance[:-1]) - movement - ra - rb


def unroll(u, v, n):
    """Signed, unwrapped change of projected reference marks about n."""
    a = u - dot(u, n)[..., None] * n
    b = v - dot(v, n)[..., None] * n
    if min(norm(a).min(), norm(b).min()) < 1.0e-6:
        raise ValueError("Degenerate cable azimuth")
    angles = np.unwrap(np.arctan2(dot(n, np.cross(a, b)), dot(a, b)))
    return (angles - angles[0]) / D2R


@dataclass(frozen=True)
class Rules:
    # Deliberate screening assumptions, not certified material ratings.
    median: float = 0.5
    gap: float = 1.0
    guide_deg: float = 20.0
    eye_deg: float = 20.0
    twist_deg: float = 90.0
    braid_deg: float = 90.0
    sag_m: float = 0.012
    padding: float = 0.001


LIMITS = Rules()


def tube_points(sim, z):
    q = z["qpos"]
    R = Rotation.from_quat(q[:, 3:7], scalar_first=True).inv()
    result = {}
    for h in sim.hands:
        k = h.side
        start = R.apply(z["tip_" + k] - q[:, :3])
        end = R.apply(z["end_" + k] - q[:, :3])
        np.testing.assert_allclose(norm(end - start), z["range_" + k], rtol=1e-12, atol=1e-10)
        result[k] = (start, end)
    return result, R


def audit(sim, z, rules=LIMITS):
    pairs, R = tube_points(sim, z)
    radii = {}
    errors = []
    logs = {}
    traces = {}
    for h in sim.hands:
        k = h.side
        start, end = pairs[k]
        direction = unit(end - start)
        Q = R * Rotation.from_quat(z["pod_" + k][:, 3:7], scalar_first=True)
        angular = unroll(h.mount @ h.jet.basis[0], Q.apply(h.jet.basis[0]), direction)
        guide = np.arccos(np.clip(direction @ h.direction, -1.0, 1.0)) / D2R
        eye = np.arccos(np.clip(dot(direction, Q.apply(h.axis)), -1.0, 1.0)) / D2R
        pad = slack_bound(start, end, z["line_" + k])
        radii[k] = h.cfg.wire_radius + pad
        sign = 1.0 if k == "l" else -1.0
        side = np.minimum(sign * start[:, 1], sign * end[:, 1])
        clear = np.minimum(side[:-1], side[1:]) - radii[k]
        active = ~z["caught_" + k]
        tensions = z["tension_" + k][active]
        if clear.min() < rules.median:
            errors.append(k + " crosses median reserve")
        if guide.max() > rules.guide_deg:
            errors.append(k + " guide angle")
        if eye.max() > rules.eye_deg:
            errors.append(k + " eye angle")
        if abs(angular).max() > rules.twist_deg:
            errors.append(k + " twist")
        if pad.max() > rules.sag_m:
            errors.append(k + " slack envelope")
        traces["twist_" + k] = angular
        traces["guide_deg_" + k] = guide
        traces["eye_deg_" + k] = eye
        traces["slack_bound_" + k] = np.r_[pad, pad[-1]]
        logs[k] = dict(
            max_twist_deg=float(abs(angular).max()),
            end_twist_deg=float(angular[-1]),
            max_guide_deg=float(guide.max()),
            max_eye_deg=float(eye.max()),
            median_margin_m=float(clear.min()),
            max_slack_bound_m=float(pad.max()),
            free_min_tension_N=float(tensions.min()),
            free_slack_s=float(np.count_nonzero(tensions <= 0.0) * sim.dt),
        )
    a, b = pairs["l"]
    c, d = pairs["r"]
    gap = margin_bound(a, b, c, d, radii["l"], radii["r"])
    # Carrier co-rotating frame. Observe the angle of the hand-to-hand
    # baseline projected perpendicular to the mean direction of extension.
    axis = unit(sum(h.direction for h in sim.hands))
    winding = unroll(a - c, b - d, axis)
    if abs(winding).max() > rules.braid_deg:
        errors.append("winding")
    if gap.min() < rules.gap:
        errors.append("line-to-line reserve")
    traces["pair_deg"] = winding
    traces["cable_clearance"] = np.r_[gap, gap[-1]]
    return dict(
        ok=not errors,
        issues=errors,
        assumptions=vars(rules),
        sides=logs,
        clearance_m=float(gap.min()),
        closest_s=float(z["t"][np.argmin(gap)]),
        max_turn_deg=float(abs(winding).max()),
        net_turns=float(winding[-1] / 360),
        max_tip_separation_m=float(norm(b - d).max()),
    ), traces


def swept_mesh(mesh, sim, z, rules=LIMITS):
    """Conservative tube against fixed surfaces and moving hand shells.

    Endpoints of a segment and paid length are interpolated linearly in each
    obstacle's local frame. A capsule at the midpoint enlarged by half the
    maximum endpoint travel covers the *whole* interval, with extra space
    for slack and padding. This is a certificate for that interpolant only.
    """
    import fcl

    from .clearance import frames
    from .common import fk
    from .condition import assemble
    from .ms_aperture import hits, skins, transform

    base = assemble("zeong_ms_wire").plant
    pairs, R = tube_points(sim, z)
    objects = skins(mesh, base, sim.cfg.sides)
    if objects.seams or np.ptp(z["qpos"][:, 7:], axis=0).any():
        raise ValueError("Expected braced arms and rigid skins")
    # In this study the rear housings are parked. A visor or arm in motion
    # must get its own swept transform like the two flying hands below.
    if sim.mother.drive:
        drive = sim.mother.drive
        if np.ptp(z["gimbal"][:, drive.aft], axis=0).max() > 1.0e-10:
            raise ValueError("Moving rear housing in braced-body sweep")
    for link, pose in fk(base.joints, z["qpos"][0, 7:]).items():
        if link in objects:
            transform(objects[link], *pose)
    results = {}
    checks = 0
    peaks = {}

    def sweep(tag, start, end, paid, obstacles, skip=0.0):
        nonlocal checks
        if not obstacles:
            return
        pad = slack_bound(start, end, paid)
        if skip:
            if norm(end - start).min() <= skip:
                results[tag + "/short"] = dict(samples=1, first_s=0.0)
                return
            start = start + skip * unit(end - start)
        a = 0.5 * (start[1:] + start[:-1])
        b = 0.5 * (end[1:] + end[:-1])
        centres = (a + b) * 0.5
        rots = frames(b - a)
        lengths = norm(b - a)
        movement = 0.5 * np.maximum(norm(np.diff(start, axis=0)), norm(np.diff(end, axis=0)))
        radius = sim.cfg.wire_radius + rules.padding + pad + movement
        peaks[tag] = float(radius.max())
        for i, (r, L) in enumerate(zip(radius, lengths, strict=True)):
            tube = fcl.CollisionObject(fcl.Capsule(r, L))
            transform(tube, centres[i], rots[i])
            for key in obstacles:
                checks += 1
                if hits(tube, objects[key]):
                    root = results.setdefault(tag + "/" + key, dict(samples=0, first_s=float(z["t"][i])))
                    root["samples"] += 1

    for side, (start, end) in pairs.items():
        fore = "fore_" + side
        paid = z["line_" + side]
        fixed = sorted(set(objects) - {fore, "l", "r"})
        sweep(side + "/body", start, end, paid, fixed)
        # Only the small disc closing the emitting pin in the GLB is exempt.
        sweep(side + "/pin", start, end, paid, [fore], 0.032)
        for other in pairs:
            pod = z["pod_" + other]
            into_hand = (R * Rotation.from_quat(pod[:, 3:7], scalar_first=True)).inv()
            centre = R.apply(pod[:, :3] - z["qpos"][:, :3])
            sweep(
                side + "/hand",
                into_hand.apply(start - centre),
                into_hand.apply(end - centre),
                paid,
                [other],
            )
    return dict(
        clear=not results,
        hits=results,
        checks=checks,
        intervals=len(z["t"]) - 1,
        extra_m=rules.padding,
        skip_pin_m=0.032,
        peak_radius_m=peaks,
    )


def lane_check(tips, eyes, limit=LIMITS):
    """Keep both lines in separate moving half-spaces including end travel."""
    center = np.array([1.0, -1.0])
    y = min((tips[:, 1] * center).min(), (eyes[:, 1] * center).min())
    gap = float(segment_gap(tips[0], eyes[0], tips[1], eyes[1]))
    return float(y), gap


class RoutingError(ValueError):
    def __init__(self, plans):
        super().__init__("No allowed station pairing keeps both umbilicals clear")
        self.plans = plans


def assignment(hands, goals, allow_swap, rules=LIMITS):
    """Choose the labels of two requested COM stations before ejection.

    No unlabeled station is mirrored or silently clipped. Times are per
    socket. Test both permutations only when assignment changes are allowed.
    """
    tips = np.stack([h.guide for h in hands])
    plans = []
    for order in [(0, 1), (1, 0)] if allow_swap else [(0, 1)]:
        picks = np.array([goals[i] for i in order])
        eyes = picks + np.stack([h.mount @ h.eye for h in hands])
        y, gap = lane_check(tips, eyes, rules)
        radius = hands[0].cfg.wire_radius
        angles = (
            np.arccos(np.clip(dot(unit(eyes - tips), np.array([h.direction for h in hands])), -1.0, 1.0))
            / D2R
        )
        lengths = norm(eyes - tips)
        problems = []
        if y - radius < rules.median:
            problems.append("median")
        if gap - 2 * radius < rules.gap:
            problems.append("crossing")
        if angles.max() > rules.guide_deg:
            problems.append("fairlead")
        if lengths.max() > hands[0].cfg.length_limit:
            problems.append("length")
        plans.append(
            dict(
                order=list(order),
                gap_m=gap - 2 * radius,
                median_m=y - radius,
                angles_deg=angles.tolist(),
                lengths_m=lengths.tolist(),
                problems=problems,
            )
        )
        if not problems:
            return picks, plans
    raise RoutingError(plans)


def split_bezier(p):
    """Bernstein coefficients for the first and second halves of a curve."""
    lo, hi = [p[0]], [p[-1]]
    while len(p) > 1:
        p = 0.5 * (p[:-1] + p[1:])
        lo.append(p[0])
        hi.append(p[-1])
    return np.stack(lo), np.stack(hi[::-1])


def return_envelope(hands, routes, begin, rules=LIMITS):
    """Sufficient continuous bounds for a carrier-relative waypoint request.

    The guide is body-fixed. Relative COM position and rotation vector are
    Bernstein curves. Convexity bounds each throughout a piece. Include the
    eye orbit due to the rotation, cable radius and allowed slack. This only
    screens the reference. The flight still needs the sensor interlocks,
    swept shell checks and post-flight winding audit.
    """
    results = {h.side: _side_envelope(h, g, begin, rules) for h, g in zip(hands, routes, strict=True)}
    return dict(ok=all(r["ok"] for r in results.values()), sides=results)


def _side_envelope(h, g, begin, rules):
    """Return bounds on one line, or its earliest uncertified subinterval."""
    if g.bridge is not None:
        raise ValueError("The hand reference must be in the carrier frame")
    r, phi = g.inbound[0], g.correction[0]
    if not np.array_equal(r.x, phi.x):
        raise ValueError("Expected common position and orientation knots")
    side = 1.0 if h.side == "l" else -1.0
    radius = h.cfg.wire_radius + rules.sag_m
    eye = h.mount @ h.eye
    misalignment = np.arccos(np.clip(h.direction @ (h.mount @ h.axis), -1.0, 1.0))
    bounds = []

    def inspect(p, w, a, b, depth):
        angle = max(norm(w))
        orbit = 2.0 * norm(eye) * np.sin(min(angle, np.pi) * 0.5)
        centres = p + eye
        y = min(side * h.guide[1], min(side * centres[:, 1]) - orbit) - radius
        line = centres - h.guide
        length = max(norm(line)) + orbit
        axis = line @ h.direction
        forward = min(axis) - orbit
        width = max(norm(line - axis[:, None] * h.direction)) + orbit
        guide = np.arctan2(width, forward) if forward > 0 else np.pi
        bend = min(np.pi, guide + angle + misalignment)
        reasons = []
        if y < max(rules.median, rules.gap * 0.5):
            reasons.append("lane")
        if length > h.cfg.length_limit:
            reasons.append("length")
        if guide > rules.guide_deg * D2R:
            reasons.append("fairlead")
        if bend > rules.eye_deg * D2R:
            reasons.append("eye")
        if reasons and depth < 8:
            m = 0.5 * (a + b)
            l1, r1 = split_bezier(p)
            l2, r2 = split_bezier(w)
            return inspect(l1, l2, a, m, depth + 1) or inspect(r1, r2, m, b, depth + 1)
        if reasons:
            return dict(ok=False, interval_s=[float(a), float(b)], problems=reasons)
        bounds.append((y, length, guide / D2R, bend / D2R))
        return None

    for j, (t0, t1) in enumerate(zip(r.x[:-1], r.x[1:], strict=True)):
        if t1 <= begin + 1.0e-8:
            continue
        blocked = inspect(r.c[:, j], phi.c[:, j], t0, t1, 0)
        if blocked:
            return blocked
    if not bounds:
        raise ValueError("Empty relative guidance interval")
    y, length, guide, bend = np.asarray(bounds).T
    return dict(
        ok=True,
        pieces=len(y),
        min_median_m=float(y.min()),
        max_length_m=float(length.max()),
        max_guide_deg=float(guide.max()),
        max_eye_deg=float(bend.max()),
    )


def monitor(mother, hands, sensors, rules=LIMITS):
    """Online stop gate for loss of lane clearance or excessive bending."""
    tips = np.array([h.guide for h in hands])
    for h, s in zip(hands, sensors, strict=True):
        if s.direction @ (mother.R @ h.direction) < np.cos(rules.guide_deg * D2R):
            return "fairlead angle"
        if s.direction @ (h.R @ h.axis) < np.cos(rules.eye_deg * D2R):
            return "eye angle"
        slack = 0.5 * np.sqrt(max(0.0, h.payout**2 - s.length**2))
        if slack > rules.sag_m:
            return "slack envelope"
        sign = 1.0 if h.side == "l" else -1.0
        y = sign * float(mother.R[:, 1] @ (s.end - mother.pos))
        if (
            min(y, sign * tips[h.id - 1, 1])
            < max(rules.median, rules.gap * 0.5) + slack + h.cfg.wire_radius
        ):
            return "cable lane"
    return None
