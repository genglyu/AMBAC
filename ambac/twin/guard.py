"""Frontal coverage and acceleration with the shield still latched.

The bearing after elbow flexion rotates the forearm. The original mass and
hardware remain unchanged, including the position of the shoulder nozzle.
Angles in the design table are pitches, abduction, twist, flexion and roll.
"""

from itertools import product
from types import SimpleNamespace

import fcl
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from . import mechanical
from .clearance import audit, frames
from .common import D2R, fk
from .envelope import Envelope, swept_cone
from .flight import norm
from .payload import FOLDER, Q0, Load, articulated_elbow, load_frames, with_roll
from .slew import Inverse, step

DIRECTORY = FOLDER / "maneuvers"
START = with_roll(Q0)
TREE = articulated_elbow()
# Rounded candidate arm poses. All are independently screened before use.
ARMS = {
    "guard": [44, 3, -41, 100, 91],
    "escort": [52, 4, -33, 110, 98],
    "high": [90, 17, -41, 113, 107],
}
# The three front plates have disjoint vertical intervals. The back pack
# does not appear in this metric, nor do the arm and leg silhouettes.
TARGETS = dict(zip(("waist", "chest", "head"), mechanical.boxes()["hull"][:3], strict=True))
CORNERS = np.array(list(product((-1.0, 1.0), repeat=3)))
EDGE = np.transpose(np.nonzero(np.triu(np.sum(CORNERS[:, None] != CORNERS[None, :], -1) == 1, 1)))


def shadow(p, A, size, face, direction=(1.0, 0.0, 0.0)):
    """Projected area in front of a specified X-facing rectangle.

    First clip the *solid* at the X-coordinate of the target. Project all
    remaining vertices and all cut edges along the oblique viewing ray, then
    intersect that convex shadow with the target rectangle. Projections
    behind the target do not count. Returns area and polygon in local Y,Z.
    """
    n = np.asarray(direction, float)
    if n[0] <= 0:
        raise ValueError("Need a light source ahead of the hull")
    center = np.asarray(face["center"])
    half = 0.5 * np.asarray(face["size"])
    v = p + (CORNERS * (np.asarray(size) * 0.5)) @ A.T
    x = center[0] + half[0]
    front = v[:, 0] > x
    if not front.any():
        return 0.0, []
    u = v[front]
    if not front.all():
        i, j = EDGE[front[EDGE[:, 0]] != front[EDGE[:, 1]]].T
        r = (x - v[i, 0]) / (v[j, 0] - v[i, 0])
        u = np.vstack([u, v[i] + r[:, None] * (v[j] - v[i])])
    proj = u[:, 1:] - ((u[:, :1] - x) / n[0]) * n[1:]
    if not np.all(np.ptp(proj, axis=0) > 1.0e-12):
        return 0.0, []
    poly = proj[ConvexHull(proj).vertices]
    for axis in range(2):
        for sign in (-1, 1):
            signed = (poly[:, axis] - center[axis + 1]) * sign - half[axis + 1]
            keep = signed <= 0
            if not keep.any():
                return 0.0, []
            if keep.all():
                continue
            result = []
            for i in range(len(poly)):
                if keep[i - 1] != keep[i]:
                    t = signed[i - 1] / (signed[i - 1] - signed[i])
                    result.append(poly[i - 1] + t * (poly[i] - poly[i - 1]))
                if keep[i]:
                    result.append(poly[i])
            poly = np.array(result)
    y, z = poly.T
    area = 0.5 * abs(y @ np.roll(z, 1) - z @ np.roll(y, 1))
    return float(area), poly.tolist()


def coverage(p, A, size, direction=(1.0, 0.0, 0.0)):
    out = {}
    a = total = 0.0
    for name, r in TARGETS.items():
        area, poly = shadow(p, A, size, r, direction)
        patch = float(np.prod(r["size"][1:]))
        out[name] = dict(percent=min(100.0, 100.0 * area / patch), shadow=poly, area_m2=area)
        a += area
        total += patch
    out["total_pct"] = 100.0 * a / total
    return out


def pose(angles):
    q = START.copy()
    q[:5] = np.array(angles) * D2R
    return q


def equipment(q):
    A = fk(TREE, q)
    return {
        k: (A[link][0] + A[link][1] @ part["center"], A[link][1], part["size"])
        for (k, link), part in zip(
            (("shield", "fore_l"), ("rifle", "fore_r")), Load().pieces(), strict=True
        )
    }


def projection(q, az=0.0, el=0.0):
    direction = Rotation.from_euler("yz", [-el, az], degrees=True).apply([1, 0, 0])
    return coverage(*equipment(q)["shield"], direction)


def check_path(q, n=61, *, main=False):
    x = START + np.linspace(0.0, 1.0, n)[:, None] * (q - START)
    jets = np.array([j.group == "main" for j in mechanical.layout("rx78")]) if main else False
    return audit("rx78", x, jets, extra=equipment(x), table=TREE)


def inverse(rig):
    return Inverse(rig, learned=False, q0=START, cap=np.full(len(START), 0.75))


def coordinate(inv, arm, preferred, free=9, steps=12):
    """Return the trunk to the initial attitude using the remaining joints.

    Keep the prescribed arm motion and project a desired leg posture onto
    the zero-total-rotation constraint on SO(3). At each shape the base rate
    follows from the full floating inertia, without a base actuator.
    """
    from scipy.optimize import minimize

    from ..steering import differential, right_jacobian
    from .slew import segment

    mid = preferred - START
    mid[:free] = arm[:free] - START[:free]
    lo, hi = inv.rig.range
    bounds = np.array([lo + 0.1 * (hi - lo), hi - 0.1 * (hi - lo)]) - START
    bounds[0, 6] = max(11 * D2R - START[6], bounds[0, 6])
    key = None
    u, v = segment(steps)

    def ev(y):
        nonlocal key
        if key is None or not np.array_equal(key[0], y):
            x = mid.copy()
            x[free:] = y
            p, d = differential(inv.conn, START + u * x, v * x, np.array([u, v]))
            rv = p.as_rotvec()
            key = y.copy(), rv, np.linalg.solve(right_jacobian(rv), d[:, free:])
        return key[1:]

    H = inv.L[free:, free:]

    def cost(y):
        r = y - mid[free:]
        return 0.5 * r @ H @ r, H @ r

    opt = minimize(
        cost,
        mid[free:],
        jac=True,
        method="SLSQP",
        bounds=bounds[:, free:].T,
        constraints=dict(type="eq", fun=lambda x: ev(x)[0], jac=lambda x: ev(x)[1]),
        options=dict(ftol=1e-9, maxiter=42),
    )
    if norm(ev(opt.x)[0]) > 5.0e-7:
        raise ValueError("Pose cannot be compensated")
    mid[free:] = opt.x
    return START + mid


def transition(q, duration, start=0.8):
    def sample(t):
        h, dh, d2 = step(np.clip((t[:, None] - start) / duration, 0.0, 1.0))
        return SimpleNamespace(
            q=START + h * (q - START), dq=dh * (q - START) / duration, ddq=d2 * (q - START) / duration**2
        )

    return dict(
        mode="keep", q=START, start=start, duration=duration, rates=0.0 * START, trajectory=sample
    )


def shoulder_trace(z, info, load=None):
    """Shield clearance of the real left shoulder side port over time."""
    if load is None:
        load = Load()
    q = z["qpos"][:, 7:]
    t = z["t"]
    port = next(p for p in mechanical.layout("rx78") if p.name == "rcs_side_l")
    x, R = fk(TREE[:3], q[:, :3])[port.link]
    x = x + R @ port.pos
    basis = R @ frames([port.axis])[0]
    center, B, size = load_frames(z, load)["shield"]
    cone = swept_cone(0.03, 0.0)
    plate = fcl.CollisionObject(fcl.Box(*size))
    req = fcl.CollisionRequest()
    blocked = np.zeros(len(q), bool)
    for i in range(len(q)):
        cone.setTransform(fcl.Transform(basis[i].copy(), x[i].copy()))
        plate.setTransform(fcl.Transform(B[i].copy(), center[i].copy()))
        blocked[i] = fcl.collide(plate, cone, req, fcl.CollisionResult()) > 0
    switches = t[1:][np.diff(blocked)]
    after = info["mid_s"]
    clear = None
    if info["release_s"] is not None and not blocked[-1]:
        clear = max(0.0, float(switches[-1] - after)) if len(switches) else 0.0
    return dict(
        start_blocked=bool(blocked[0]),
        last_blocked=bool(blocked[-1]),
        switches_s=switches.tolist(),
        clear_after_release_s=clear,
    )


def quality(rig, q):
    e = Envelope(rig, q, 0.50)
    result = {"min": e.radius(tolerance=0.0001)["radius_kN"] * 1000.0 / rig.mass}
    for k, n in zip(
        ("right", "back", "left", "pack"), ([0, -1, 0], [-1, 0, 0], [0, 1, 0], e.nominal[0]), strict=True
    ):
        result[k] = e.ray(np.asarray(n))[0] * 1000.0 / rig.mass
    result["pack_deg"] = e.half[:2].tolist()
    result["blocked"] = [k for k, v in e.obstructions.items() if v["limit"] < 0]
    return result


# Compact set of leg preferences retained from a search. Each is only
# a starting point. SLSQP solves the exact attitude condition afterwards.
BIAS = dict(guard=(42, 36, 9, 17), escort=(55, 36, 9, 17), high=(42, 36, 5, 33))
GUARDS = ("arm_only", *ARMS)


def balanced_pose(rig, name):
    arm = pose(ARMS["guard" if name == "arm_only" else name])
    if name == "arm_only":
        return arm
    a, b, free, c = BIAS[name]
    preferred = START.copy()
    preferred[[10, 16, 6, 11, 17, 12, 18]] = D2R * np.array([a, b, c, -16, -16, 12, 20])
    return coordinate(inverse(rig), arm, preferred, free=free, steps=28)
