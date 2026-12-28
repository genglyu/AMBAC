"""Replay a recorded wired flight on the supplied MSN-02 triangle surfaces.

No skin forces in MuJoCo. A mesh, line, or exhaust hit invalidates the
clear-flight interpretation from the first bad sample onward.
"""

from itertools import combinations

import fcl
import numpy as np
from scipy.spatial.transform import Rotation

from .clearance import frames
from .condition import assemble
from .ms_aperture import Aperture, Audit, HullExhaust, fired, gap, hits, skins, transform
from .ms_module import CAP
from .ms_release import components
from .plume import CORE_DEG


def trajectory(z, s, base):
    """Independent transforms to the hull, including a check on both anchors."""
    q = z["qpos"]
    inv = Rotation.from_quat(q[:, 3:7], scalar_first=True).inv()
    pod = z["pod_" + s]
    x = inv.apply(pod[:, :3] - q[:, :3])
    R = (inv * Rotation.from_quat(pod[:, 3:7], scalar_first=True)).as_matrix()
    start = inv.apply(z["tip_" + s] - q[:, :3])
    end = inv.apply(z["end_" + s] - q[:, :3])
    centre = base.pivots["elbow_" + s] + components(base, s)[0]["com"]
    seat = x + R @ (np.array(base.scan["mounts"][s]["seat_m"]) - centre)
    np.testing.assert_allclose(seat, inv.apply(z["seat_" + s] - q[:, :3]), atol=1e-8)
    np.testing.assert_allclose(np.linalg.norm(end - start, axis=1), z["range_" + s], atol=1e-8)
    return x, R, start, end


def verify_wire(mesh, cfg, z, *, stride=1, angle=5.0):
    """Bound unknown cable shape by the prolate spheroid's minor radius.

    Any point along an unstretched slack line must lie in the ellipsoid
    with the two anchor points as foci and major axis equal to paid length.
    Its distance to the straight segment never exceeds its minor radius.
    The first 32 mm of the fairlead belong to the cap at the pin tip. Test
    this exception only for the pin mesh, never for a jet or the free unit.
    """
    sides = cfg.sides
    p = assemble("zeong_ms_wire").plant
    craft = assemble("zeong_ms_wire_free_" + sides).plant
    objs = skins(mesh, p, sides, split=True)
    ids = [
        i
        for i, j in enumerate(craft.ports)
        if j.group == "main" or j.name.startswith(("back_", "chest_"))
    ]
    engine = HullExhaust(craft, z, objs, ids if "gimbal" in z else (), angle=angle)
    bodies = set(objs) - set(sides)
    shots = {}
    jets = {}
    paths = {}
    directions = {}
    pad = {}
    cable = {}
    for s in sides:
        cfg0 = p.scan["mounts"][s]
        origin = p.pivots["elbow_" + s] + components(p, s)[0]["com"]
        jets[s] = [Aperture(mark, origin) for mark in cfg0["outlets"]]
        shots[s] = fired(z["forces_" + s])
        paths[s] = trajectory(z, s, p)
        x, R, start, end = paths[s]
        directions[s] = frames(end - start)
        pad[s] = 0.5 * np.sqrt(np.maximum(0.0, z["line_" + s] ** 2 - z["range_" + s] ** 2))
        cable[s] = "line_" + s
    log = Audit(z["t"])
    mindist = {s: np.inf for s in sides}
    used = 0
    for i in range(0, len(z["t"]), stride):
        used += 1
        log.t = float(z["t"][i])
        for s in sides:
            x, R, start, end = paths[s]
            transform(objs[s], x[i], R[i])
            D = z["range_" + s][i]
            # Round tube and hemispherical caps, including any slack allowance.
            radius = cfg.wire_radius + pad[s][i]
            axis = directions[s][i]
            middle = (start[i] + end[i]) * 0.5
            obj = fcl.CollisionObject(fcl.Capsule(radius, D))
            transform(obj, middle, axis)
            objs[cable[s]] = obj
        engine.audit(i, log)
        for s in sides:
            hand = objs[s]
            x, R, start, end = paths[s]
            # The pin tip is closed in the artistic mesh. Only that piece
            # is checked with the port recessed 32 mm in the cable segment.
            link = "fore_" + s
            for name in bodies:
                log.hit("contact", s + "/" + name, hits(hand, objs[name]))
            if z["axial_" + s][i] < 0.5:
                mindist[s] = min(mindist[s], gap(hand, objs[link]))
            for name in bodies | set(sides):
                wire = objs[cable[s]]
                if name == link:
                    D = z["range_" + s][i]
                    skip = 0.032
                    if D <= skip:
                        log.hit("fairlead", s + "/length", True)
                        continue
                    radius = cfg.wire_radius + pad[s][i]
                    wire = fcl.CollisionObject(fcl.Capsule(radius, D - skip))
                    ax = directions[s][i]
                    transform(wire, 0.5 * (start[i] + end[i] + skip * ax[:, 2]), ax)
                log.hit("cable", s + "/" + name, hits(wire, objs[name]))
            for j in np.flatnonzero(shots[s][i]):
                vol = jets[s][j].volume(z["axes_" + s][i, j], angle)
                transform(vol, x[i], R[i])
                for name, o in objs.items():
                    if log.hit("hand", f"{s}{j + 1}/" + name, hits(vol, o)):
                        core = jets[s][j].volume(z["axes_" + s][i, j], min(CORE_DEG, angle))
                        transform(core, x[i], R[i])
                        log.exposure.touch(
                            f"hand_{j + 1}_{s}",
                            str(name),
                            i,
                            z["forces_" + s][:, j],
                            CAP,
                            core=hits(core, o),
                            protected=name.startswith("line_"),
                        )
        for a, b in combinations(sides, 2):
            log.hit("contact", a + "/" + b, hits(objs[a], objs[b]))
            log.hit("cable", a + "/" + b + "_line", hits(objs[cable[a]], objs[cable[b]]))
    return dict(
        frames=used,
        stride=stride,
        half_angle_deg=angle,
        extent_m=34.0,
        start_m=0.032,
        max_sag_bound_m={s: float(o.max()) for s, o in pad.items()},
        min_pin_clearance_m=mindist,
        **log.summary(),
    )
