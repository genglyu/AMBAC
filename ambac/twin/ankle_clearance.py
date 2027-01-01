"""Verify the shank / foot envelope on the registered rigid flight surfaces."""

import json
from math import sin

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial.transform import Rotation

from .common import fk
from .installed import published
from .ms_aperture import gap, hits, load_mesh, transform
from .ms_inputs import UNPACKED
from .ms_separation import shell


def exterior(vertices, triangles):
    """Weld texture seams and separate the socket insert from the outer armour.

    Only one connected component extends a metre above the ankle centre.
    Its upper faces already intersect the shin at the GLB bind pose. Retain
    the bottom of this component, all guards, the sole, toe and heel.
    """
    ids, index = np.unique(triangles.ravel(), return_inverse=True)
    _, weld = np.unique(vertices[ids].round(4), axis=0, return_inverse=True)
    faces = weld.ravel()[index].reshape(-1, 3)
    edges = np.column_stack((faces.ravel(), np.roll(faces, 1, axis=1).ravel()))
    graph = coo_matrix((np.ones(len(edges)), edges.T))
    _, labels = connected_components(graph, directed=False)
    group = labels[faces[:, 0]]
    height = vertices[triangles, 2].max(axis=1)
    (insert,) = np.unique(group[height > 1.0])
    internal = (group == insert) & (height > 0)
    return triangles[~internal], triangles[internal]


def check(plant, mesh, side, clearance=0.010):
    """Bound clearance on the closed two-axis rectangle, including between samples."""
    vertices, triangles, bones, links = mesh
    joints = [j for j in plant.joints if j.link in (f"ankle_roll_{side}_bearing", f"foot_{side}")]
    roll, pitch = joints
    if pitch.parent != roll.link or np.any(pitch.origin):
        raise ValueError("Expected coincident axes")
    zero = fk(plant.joints, 0 * plant.q)[pitch.link][0]
    pos = vertices - zero
    assignment = np.array([links[b] for b in bones])

    def faces(link):
        involved = assignment[triangles] == link
        # The Zaku also has a flexible tube spanning the knee. It is
        # attached to the thigh and shank, outside this rigid pair.
        mixed = triangles[involved.any(axis=1) & ~involved.all(axis=1)]
        if len(mixed) and (link != roll.parent or pos[mixed, 2].min() < 4):
            raise ValueError("Unexpected triangle across rigid links")
        return triangles[involved.all(axis=1)]

    shin = faces(roll.parent)
    outside, socket = exterior(pos, faces(pitch.link))
    origin = np.zeros(3)
    shank, foot, pin = (shell(pos, f, origin) for f in (shin, outside, socket))
    if not hits(shank, pin):
        raise ValueError("Recheck the ankle insert against the source mesh")
    axes = np.array([j.axis for j in joints])
    limits = np.array([plant.model.joint(j.name).range for j in joints])
    if not np.allclose(limits, np.deg2rad([j.limits for j in joints]), rtol=0, atol=1e-12):
        raise ValueError("URDF and rig disagree")
    if not np.array_equal(axes @ axes.T, np.eye(2)):
        raise ValueError("Expected two orthogonal unit axes")

    def distance(point):
        a, b = Rotation.from_rotvec(axes * point[:, None]).as_matrix()
        transform(foot, origin, a @ b)
        return float(gap(shank, foot))

    neutral = distance(np.zeros(2))
    # The legacy 30 degree roll really did drive the exterior into the shin.
    if neutral <= 0 or distance(np.deg2rad([30, 0])) > 0:
        raise ValueError("Failed the separated / intersecting controls")
    radius = np.linalg.norm(pos[np.unique(outside)], axis=1).max()
    cells = [(limits[:, 0], limits[:, 1])]
    lower = minimum = float("inf")
    probes = 0
    while cells:
        lo, hi = cells.pop()
        mid = (lo + hi) / 2
        d = distance(mid)
        probes += 1
        if not np.isfinite(d) or d <= clearance or probes > 50000:
            raise ValueError(f"{plant.name} {side} at {np.rad2deg(mid)}: {d:g} m")
        minimum = min(minimum, d)
        # The angle from the centre is at most the sum of both half
        # widths. The resulting chord bounds displacement of *every*
        # surface point and thus the change of minimum shell distance.
        bound = d - 2 * radius * sin((hi - lo).sum() / 4)
        if bound >= clearance:
            lower = min(lower, bound)
            continue
        axis = np.argmax(hi - lo)
        left, right = hi.copy(), lo.copy()
        left[axis] = right[axis] = mid[axis]
        cells.extend([(lo, left), (right, hi)])
    return dict(
        limits_deg=np.rad2deg(limits).tolist(),
        shin_faces=len(shin),
        foot_faces=len(outside),
        socket_faces=len(socket),
        probes=probes,
        neutral_m=neutral,
        sampled_min_m=minimum,
        lower_bound_m=lower,
    )


def audit(key):
    plant = published(key)
    mesh = load_mesh(UNPACKED, key)
    return dict(
        urdf=plant.data["urdf_sha256"],
        glb=plant.data["glb_sha256"],
        feet={side: check(plant, mesh, side) for side in ("l", "r")},
    )


if __name__ == "__main__":
    print(json.dumps({key: audit(key) for key in ("rx78", "zaku")}, indent=2))
