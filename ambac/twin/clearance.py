"""Separate audits of the analytical vehicle and optional visual shell.

Only the analytical body boxes and plume volumes enter the physical test.
The skin check diagnoses retargeting artefacts, independently of that test.
"""

from itertools import combinations

import fcl
import numpy as np

from . import OUT, mechanical
from .asset import Source
from .common import unit
from .rig import anchors, appearance, visual_fk


def obj(vertices, faces):
    model = fcl.BVHModel()
    model.beginModel(len(faces), len(vertices))
    model.addSubModel(np.ascontiguousarray(vertices, float), np.ascontiguousarray(faces, np.int32))
    model.endModel()
    return fcl.CollisionObject(model)


def funnel(r0, degrees, extent=34, n=16, solid=False):
    """Closed circumscribed polygonal plume along -Z, starting below the lip."""
    a = np.arange(n) * (np.pi * 2 / n)
    rim = np.column_stack([np.cos(a), np.sin(a)]) / np.cos(np.pi / n)
    levels = (0.032, extent)
    vertices = np.vstack(
        [np.column_stack([rim * (r0 + d * np.tan(np.deg2rad(degrees))), np.full(n, -d)]) for d in levels]
    )
    if solid:
        faces = [list(range(n)), list(reversed(range(n, 2 * n)))]
        for j in range(n):
            p = (j + 1) % n
            faces.append([j, n + j, n + p, p])
        encoded = [v for f in faces for v in [len(f), *f]]
        return fcl.CollisionObject(fcl.Convex(vertices, len(faces), encoded))
    polys = []
    for j in range(n):
        p = (j + 1) % n
        polys.extend([[j, n + j, p], [p, n + j, n + p]])
    for j in range(1, n - 1):
        polys.extend([[0, j, j + 1], [n, n + j + 1, n + j]])
    return obj(vertices, polys)


def frames(axis):
    u = unit(axis)
    first = unit(np.cross(np.eye(3)[np.argmin(abs(u), axis=1)], u))
    return np.stack([first, np.cross(u, first), u], axis=-1)


class VisualCheck:
    def __init__(self, key, full=False, degrees=5.0):
        self.key = key
        self.data = appearance(key)
        self.ports = self.data["ports"]
        self.n = len(self.ports)
        self.anchors = anchors(key)
        self.order = list(self.anchors)
        self.keys = [x["name"] for x in self.ports]
        self.mounted = [x["link"] for x in self.ports]
        self.seats = np.array([p["pos"] for p in self.ports])
        self.dirs = np.array([p["axis"] for p in self.ports])
        self.basis = frames(self.dirs)
        src = Source.__new__(Source)
        src.load(OUT / key / ("rigged.glb" if full or key == "rx78" else "preview.glb"))
        self.shells = {}
        for k, origin in self.anchors.items():
            p, f = [], []
            m = 0
            for prim in src.obj["meshes"][0]["primitives"]:
                if prim["extras"]["link"] != k:
                    continue
                points = src.array(prim["attributes"]["POSITION"])[:, [2, 0, 1]] - origin
                indices = src.array(prim["indices"]).astype(np.int32).reshape(-1, 3)
                p.append(points)
                f.append(indices + m)
                m += len(points)
            self.shells[k] = obj(np.vstack(p), np.vstack(f))
        radius = {"main": 0.35, "calf": 0.135, "rcs": 0.03, "sole": 0.14, "kit": 0.14}
        self.cones = [funnel(radius[v["group"]], degrees) for v in self.ports]
        self.test = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)
        self.adjacent = []
        pairs = [
            ("hull", "upper"),
            ("upper", "fore"),
            ("hull", "thigh"),
            ("thigh", "shin"),
            ("shin", "foot"),
        ]
        for s in ("_l", "_r"):
            self.adjacent.extend((a + s if a != "hull" else a, b + s) for a, b in pairs)
        self.free = [(a, b) for a, b in combinations(self.order, 2) if (a, b) not in self.adjacent]

    def touches(self, a, b):
        return fcl.collide(a, b, self.test, fcl.CollisionResult()) > 0

    def at(self, q, active=None, pairs=True, *, steering=None):
        return self.at_pose(visual_fk(self.key, q), active, pairs, steering=steering)

    def at_pose(self, pose, active=None, pairs=True, *, steering=None):
        for k, o in self.shells.items():
            p, A = pose[k]
            o.setTransform(fcl.Transform(A.copy(), p.copy()))
        collisions = (
            [(a, b) for a, b in self.free if self.touches(self.shells[a], self.shells[b])]
            if pairs
            else []
        )
        hits = {}
        for i in range(self.n) if active is None else active:
            p, A = pose[self.mounted[i]]
            cone = self.cones[i]
            basis = self.basis[i]
            exit_pos = self.seats[i]
            if steering is not None and i in steering:
                origin, actual = steering[i]
                k = np.cross(origin, actual)
                a = self.dirs[i]
                new = a + np.cross(k, a) + np.cross(k, np.cross(k, a)) / (1 + np.dot(origin, actual))
                basis = frames(new[None, :])[0]
                length = 0.34 if self.ports[i]["group"] == "main" else 0.13
                exit_pos = exit_pos - length * new
            cone.setTransform(fcl.Transform(A @ basis, p + A @ exit_pos))
            for k, o in self.shells.items():
                if self.touches(o, cone):
                    hits.setdefault(self.keys[i], []).append(k)
        return collisions, hits


RADII = {"main": 0.35, "calf": 0.135, "sole": 0.14, "kit": 0.14, "rcs": 0.03}


def audit(
    key,
    q,
    enabled=None,
    degrees=5.0,
    *,
    steering=None,
    sites=None,
    extra=None,
    table=None,
    prototype=None,
    exposure=None,
):
    """Check every supplied sample. Sphere culling is conservative, with
    FCL box-box and box-solid-frustum narrow phase for surviving pairs.
    enabled can be an (N, ports) matrix or one static mask.
    """
    from .common import fk

    if prototype is not None:
        if prototype.name != key or table is not None:
            raise ValueError("Prototype supplies its own joint tree")
        table = prototype.joints
    if table is None:
        table = mechanical.joints()
    q = np.asarray(q).reshape(-1, len(table))
    tree = fk(table, q)
    ports = prototype.ports if prototype is not None else mechanical.layout(key)
    enabled = np.broadcast_to(
        True if enabled is None else np.asarray(enabled, bool), (len(q), len(ports))
    )
    box_data = []
    waist_rifle = set()
    parts = prototype.parts if prototype is not None else mechanical.boxes()
    for link, boxes in parts.items():
        origin, A = tree[link]
        for box in boxes:
            p = origin + A @ box["center"]
            radius = np.linalg.norm(box["size"]) * 0.5
            collision = fcl.CollisionObject(fcl.Box(*box["size"]))
            if box.get("ignore_backpack") and key == "rx78" and link == "hull":
                waist_rifle.add(id(collision))
            basis = A @ box["rotation"] if "rotation" in box else A
            box_data.append((link, p, basis, radius, collision))
    for link, (p, A, size) in (extra or {}).items():
        collision = fcl.CollisionObject(fcl.Box(*size))
        box_data.append((link, p, A, np.linalg.norm(size) * 0.5, collision))
    req = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)

    def hit(a, b):
        return fcl.collide(a, b, req, fcl.CollisionResult()) > 0

    def transform(o, R, t):
        o.setTransform(fcl.Transform(np.ascontiguousarray(R), np.ascontiguousarray(t)))

    collisions = {}
    adjacent = {
        frozenset([l + s if l != "hull" else l, r + s])
        for s in ("_l", "_r")
        for l, r in (
            ("hull", "upper"),
            ("upper", "fore"),
            ("hull", "thigh"),
            ("thigh", "shin"),
            ("shin", "foot"),
        )
    }
    if prototype is not None:
        adjacent = prototype.adjacent_links()
    for (l, p, A, r, a), (k, v, B, t, b) in combinations(box_data, 2):
        if l == k or frozenset([l, k]) in adjacent:
            continue
        near = ((p - v) ** 2).sum(1) <= (r + t) ** 2
        for i in np.flatnonzero(near):
            transform(a, A[i], p[i])
            transform(b, B[i], v[i])
            if hit(a, b):
                collisions[f"{l}/{k}"] = int(i)
                break
    plume = {}
    if not enabled.any():
        return dict(samples=len(q), body=collisions, plume=plume, passed=not collisions)
    axes = frames([p.axis for p in ports])
    slope = np.tan(np.deg2rad(degrees))
    radii = [getattr(p, "radius_m", None) or RADII[p.group] for p in ports]
    cones = {r: funnel(r, degrees, solid=True) for r in set(radii)}
    if exposure is not None:
        from .plume import CORE_DEG

        tracker, levels, capacities = exposure
        cores = {r: funnel(r, CORE_DEG, solid=True) for r in set(radii)}
    for j, p in enumerate(ports):
        mask = enabled[:, j]
        if not mask.any():
            continue
        c, A = tree[p.link]
        if sites is not None and j in sites:
            c = c + np.einsum("nij,nj->ni", A, sites[j])
        else:
            c = c + A @ p.pos
        U = A @ (frames(steering[j]) if steering is not None and j in steering else axes[j])
        u = U[:, :, 2]
        for link, x, B, r, b in box_data:
            if p.group == "main" and id(b) in waist_rifle:
                continue
            # A necessary condition for a point in the cone is that the
            # circumscribed sphere of this box intersects the enlarged cone.
            d = c - x
            h = (u * d).sum(1)
            lateral2 = (d * d).sum(1) - h * h
            limit = r + (radii[j] + np.maximum(0, h + r) * slope) / np.cos(np.pi / 16)
            nearby = mask & (h + r >= 0.032) & (h - r <= 34) & (lateral2 <= limit**2)
            cone = cones[radii[j]]
            for i in np.flatnonzero(nearby):
                transform(b, B[i], x[i])
                transform(cone, U[i], c[i])
                if hit(b, cone):
                    if exposure is None:
                        plume[f"{p.name}/{link}"] = int(i)
                        break
                    core = cores[radii[j]]
                    transform(core, U[i], c[i])
                    tracker.touch(p.name, link, i, levels[:, j], capacities[j], core=hit(b, core))
                    plume.setdefault(f"{p.name}/{link}", int(i))
    return dict(samples=len(q), body=collisions, plume=plume, passed=not (collisions or plume))
