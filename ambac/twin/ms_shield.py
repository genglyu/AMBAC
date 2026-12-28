"""Register the separate supplied shield against the left forearm socket.

The origin of Bone_0 is behind the lower face of the circular connector.
Keep its reference axes, fit the standoff on the arm and use the complete
envelope as a homogeneous inertial proxy. The detailed shell is used for
clearance, plume checks and projected coverage, never as a mass model.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from .build import write
from .ms_cargo import OUT, binary
from .ms_inputs import SHIELD_HASH, SHIELD_MEMBER, UNPACKED, models_at
from .ms_model import measurements
from .ms_scan import ROT

REGISTRATION = OUT / "rx78" / "shield.json"
PIN = 21
FOREARM = 14
GRIP = 16
AXIS_OFFSET_M = 0.85
LATCH_GAP_M = 0.020
BODY = "models/RX-78-2.glb"


def index(model, bone):
    return next(i for i, n in enumerate(model.obj["nodes"]) if n["name"] == f"Bone_{bone}")


def survey(source, offset=AXIS_OFFSET_M):
    with models_at(source) as inputs:
        arm, rig_hash = binary(inputs, BODY)
        plate, digest = binary(inputs, SHIELD_MEMBER)
    if digest != SHIELD_HASH or rig_hash != measurements()["models"]["rx78"]["sha256"]:
        raise ValueError("Shield and carrier must match the supplied survey")
    units = measurements()["models"]["rx78"]["scale"]
    elbow, anchor, hand = (index(arm, j) for j in (FOREARM, PIN, GRIP))
    if arm.parent[anchor] != elbow or arm.parent[arm.parent[hand]] != elbow:
        raise ValueError("Unexpected left forearm hierarchy")
    mount = arm.world[anchor]
    root = index(plate, 0)
    local = plate.world[root]
    scale = units * np.cbrt(np.linalg.det(mount[:3, :3]) / np.linalg.det(local[:3, :3]))
    orientation = ROT @ (mount[:3, :3] @ np.linalg.inv(local[:3, :3])) @ ROT.T * (units / scale)
    np.testing.assert_allclose(orientation, np.eye(3), atol=1e-5)
    origin = local[:3, 3]
    socket = (mount[:3, 3] - arm.world[elbow][:3, 3]) @ ROT.T * units
    palm = (arm.world[hand][:3, 3] - arm.world[elbow][:3, 3]) @ ROT.T * units
    pin = socket + np.array([0.0, offset, 0.0])
    vertices = []
    triangles = []
    refs = []
    for i, surface in enumerate(plate.surfaces()):
        if not np.all(surface.labels == root):
            raise ValueError("Expected rigid shield skin")
        coords = (surface.p - origin) @ ROT.T * scale
        triangles.extend(surface.faces + len(vertices))
        vertices.extend(coords)
        refs.extend(
            (i, int(j), len(vertices) - len(coords) + int(j))
            for j in np.unique([*coords.argmin(0), *coords.argmax(0)])
        )
    raw = np.asarray(vertices)
    lo, hi = raw.min(0), raw.max(0)
    centre = (lo + hi) / 2
    v = raw - centre
    # Points within a millimetre of the rear face of the circular boss.
    rear = raw[abs(raw[:, 1] - lo[1]) < 0.001]
    radii = np.linalg.norm(rear[:, [0, 2]], axis=1)
    radius = float(np.median(radii))
    if len(rear) < 8 or np.ptp(radii) > 0.005 or not (0.30 < radius < 0.35):
        raise ValueError("Connector geometry differs from the survey")
    bottom = 0.56
    top = pin[1] + lo[1] - LATCH_GAP_M
    if top <= bottom:
        raise ValueError("Connector is recessed into the forearm")
    adapter = dict(
        mass=0.0,
        center=[pin[0], (top + bottom) / 2, pin[2]],
        size=[2 * radius, top - bottom, 2 * radius],
    )
    report = dict(
        member=SHIELD_MEMBER,
        sha256=digest,
        arm_sha256=rig_hash,
        frame="Left elbow + shell-local [Z, X, Y]. No independent wrist motion.",
        origin=origin.tolist(),
        scale=scale,
        root=0,
        socket=PIN,
        elbow=FOREARM,
        palm=GRIP,
        socket_m=socket.tolist(),
        palm_m=palm.tolist(),
        pin_m=pin.tolist(),
        center_m=(pin + centre).tolist(),
        size_m=(hi - lo).tolist(),
        offset_m=offset,
        mount_to_center_m=centre.tolist(),
        connector_radius_m=radius,
        connector_count=len(rear),
        gap_m=LATCH_GAP_M,
        vertices=len(vertices),
        triangles=len(triangles),
        adapter=adapter,
        samples=[[i, 0, j, *v[n].tolist()] for i, j, n in refs],
    )
    return report, v, np.asarray(triangles, dtype=np.int32)


def registered(source):
    report, v, f = survey(source)
    if report != json.loads(REGISTRATION.read_text()):
        raise ValueError("Shield measurement changed. Compare the registrations before replay.")
    return report, v, f


def projected(vertices, faces, *, plane=1.18, step=0.01):
    """Union of forward-facing ray hits on a 2.7 by 4.5 m frontal window.

    Interpolate depth at pixel centres so triangles crossing x=plane
    contribute only on the side in front of the window. Count holes once.
    """
    image = np.zeros((round(4.5 / step), round(2.7 / step)), bool)
    lo = np.array([-1.35, 0.25]) + step / 2
    for tri in vertices[faces]:
        if max(tri[:, 0]) < plane:
            continue
        points = (tri[:, 1:] - lo) / step
        j0, k0 = np.maximum(np.ceil(points.min(0)).astype(int), 0)
        j1, k1 = np.minimum(np.floor(points.max(0)).astype(int) + 1, image.shape[::-1])
        if j0 >= j1 or k0 >= k1:
            continue
        (i, j), (x, y) = points[1:] - points[0]
        det = i * y - j * x
        if abs(det) < 1e-11:
            continue
        u = np.arange(j0, j1)[None, :] - points[0, 0]
        w = np.arange(k0, k1)[:, None] - points[0, 1]
        e, f = (u * y - w * x) / det, (i * w - j * u) / det
        visible = (e >= 0) & (f >= 0) & (e + f <= 1)
        if min(tri[:, 0]) < plane:
            visible &= ((1 - e - f) * tri[0, 0] + e * tri[1, 0] + f * tri[2, 0]) >= plane
        image[k0:k1, j0:j1] |= visible
    return image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, nargs="?", default=UNPACKED)
    parser.add_argument("--check", action="store_true")
    opt = parser.parse_args()
    info, _, _ = registered(opt.source) if opt.check else survey(opt.source)
    if not opt.check:
        REGISTRATION.parent.mkdir(exist_ok=True, parents=True)
        write(REGISTRATION, info)
    print(SHIELD_MEMBER, np.round(info["size_m"], 5), np.round(info["pin_m"], 5))


if __name__ == "__main__":
    main()
