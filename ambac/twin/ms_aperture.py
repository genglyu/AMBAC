"""Solid finite exhaust volumes and rigid shell transformations for MS studies."""

from pathlib import Path
from tempfile import TemporaryDirectory

import fcl
import numpy as np
from scipy.spatial.transform import Rotation

from .clearance import RADII, frames, funnel, obj
from .common import D2R, fk, unit
from .ms_audit import mesh_data
from .ms_exhaust import exit_cone
from .ms_inputs import models_at
from .ms_model import measurements
from .ms_release import components
from .ms_separation import shell
from .plume import CORE_DEG, Exposure


def load_mesh(path, key):
    with models_at(path) as z, TemporaryDirectory() as tmp:
        file = Path(tmp) / (key + ".glb")
        file.write_bytes(z.read(measurements()["models"][key]["member"]))
        return mesh_data(file, key)


def transform(o, x, R):
    o.setTransform(fcl.Transform(np.ascontiguousarray(R), np.ascontiguousarray(x)))


def hits(a, b):
    return bool(fcl.collide(a, b, fcl.CollisionRequest(), fcl.CollisionResult()))


def gap(a, b):
    return fcl.distance(a, b, fcl.DistanceRequest(), fcl.DistanceResult())


def pitch(n):
    return np.arctan2(n[..., 0], n[..., 2])


class Aperture:
    """Fixed rectangular exit with an oblique expanding stream.

    For each plane at distance z along the flange normal, the plume centre
    shifts by its actual exhaust slope. tan(beta+alpha)-tan(beta) bounds
    every change of projected slope in the half-angle alpha ball (beta is
    deflection). Expanding a rectangle by that amount in both coordinates
    encloses the circular spread including its corners.
    """

    signs = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])
    faces = [[0, 1, 2, 3], [7, 6, 5, 4]] + [[i, i + 4, (i + 1) % 4 + 4, (i + 1) % 4] for i in range(4)]
    encoded = [i for face in faces for i in [4, *face]]

    def __init__(self, mark, origin=None):
        self.loc = np.array(mark["center_m"])
        n = self.normal = unit(mark["axis"])
        corners = np.array(mark["corners_m"])
        a = corners[1] - corners[0]
        x = unit(a - (n @ a) * n)
        self.basis = np.array([x, np.cross(n, x)])
        self.size = np.max(abs((corners - self.loc) @ self.basis.T), axis=0)
        np.testing.assert_allclose(np.sort(2 * self.size), np.sort(mark["span_m"]), atol=0.00001)
        self.pad = float(np.max(abs((corners - self.loc) @ n)))
        if origin is not None:
            self.loc -= origin

    def vertices(self, direction, angle=5.0, extent=34.0):
        n = self.normal
        cos = min(1.0, float(n @ direction))
        if cos < 0.5:
            raise ValueError("Grille deflection outside model")
        beta = np.arccos(cos)
        slope = np.tan(beta + angle * D2R) - np.tan(beta)
        face = self.signs[None] * (
            self.size[None, None] + slope * np.array([0.032, extent])[:, None, None]
        )
        offset = self.loc - np.array([0.032, extent])[:, None] * direction / cos
        return (offset[:, None, :] + face @ self.basis).reshape(-1, 3)

    def volume(self, direction, angle=5.0, extent=34.0):
        v = self.vertices(direction, angle, extent)
        return fcl.CollisionObject(fcl.Convex(v, 6, self.encoded))


class Surfaces(dict):
    """Keep triangles crossing the MS-06 knees, with per-vertex motion."""

    def __init__(self, v, f, origin, link):
        self.seams = []
        rigid = (link[f] == link[f[:, 0:1]]).all(1)
        group = link[f[:, 0]]
        super().__init__(
            {k: shell(v, f[rigid & (group == k)], origin[k]) for k in np.unique(group[rigid])}
        )
        if not rigid.all():
            index, rev = np.unique(f[~rigid], return_inverse=True)
            self.faces = rev.reshape(-1, 3)
            self.vertices = np.empty((len(index), 3))
            for k in np.unique(link[index]):
                mask = link[index] == k
                self.seams.append((k, mask, v[index[mask]] - origin[k]))

    def move(self, pose):
        if self.seams:
            for k, mask, local in self.seams:
                p, A = pose[k]
                self.vertices[mask] = p + local @ A.T
            self["seam"] = obj(self.vertices, self.faces)


def skins(mesh, p, sides="", *, split=False):
    """Partition moving exit bones separately from hull and braced arm."""
    v, f, labels, lookup = mesh
    root = fk(p.joints, p.q * 0)
    select = lookup.copy()
    for cap in p.scan.get("armour", {}).values():
        select[cap["bone"]] = cap["link"]
    origin = {k: x for k, (x, _) in root.items()}
    for side in sides:
        pick = p.scan["mounts"][side]
        select[pick["bone"]] = side
        origin[side] = p.pivots["elbow_" + side] + components(p, side)[0]["com"]
    if split:
        for r in p.registration:
            if r.get("rear") or (p.name in ("rx78", "zaku") and r["name"].startswith("main_")):
                k = r["name"]
                select[r["bone"]] = k
                origin[k] = np.zeros(3)
    return Surfaces(v, f, origin, np.array([select[x] for x in labels]))


class Streams:
    """Full flange and any moving bell or single-axis housing in hull coordinates."""

    def __init__(self, p, angle=5.0, extent=34.0):
        self.p = p
        self.angle = angle
        self.extent = extent
        self.marks = {r["name"]: r for r in p.registration}
        self.rect = {
            r["name"]: Aperture(r, np.subtract(r["center_m"], r["local_m"]))
            for r in p.registration
            if r.get("format") == "rectangular" and not r.get("independent")
        }
        self.groups = {}
        self.funnels = {}
        self.steer = []
        for i, j in enumerate(p.ports):
            self.groups[j.name] = i
            m = self.marks.get(j.name, {})
            if m.get("rear") or (p.name in ("rx78", "zaku") and j.group == "main"):
                self.steer.append(i)
            if j.name not in self.rect:
                radius = j.radius_m or RADII[j.group]
                self.funnels[i] = funnel(radius, angle, n=32, extent=extent, solid=True)

    def replace_shells(self, objects, n):
        for j in self.steer:
            jet = self.p.ports[j]
            mark = self.marks[jet.name]
            pivot = np.asarray(mark["pivot_m"])
            if mark.get("rear"):
                alpha = pitch(n[j]) - pitch(np.asarray(mark["axis"]))
                A = Rotation.from_euler("y", alpha).as_matrix()
            else:
                k = np.array([-n[j, 1], n[j, 0], 0.0])
                w = np.sqrt(0.5 * (1.0 + n[j, 2]))
                A = Rotation.from_quat(np.r_[k / (2 * w), w]).as_matrix()
            transform(objects[jet.name], pivot - A @ pivot, A)

    def jet(self, i, n, x, R, *, flange=True):
        """n and x in link axes, R and origin from FK of the link."""
        j = self.p.ports[i]
        mark = self.marks.get(j.name, {})
        u, A = R
        if j.name in self.rect:
            rect = self.rect[j.name]
            if mark.get("rear"):
                beta = pitch(n) - pitch(rect.normal)
                pivot = np.asarray(mark["pivot_m"])
                H = Rotation.from_euler("y", beta).as_matrix()
                vol = rect.volume(rect.normal, self.angle, self.extent)
                transform(vol, pivot - H @ pivot, H)
                return vol
            vol = rect.volume(n, self.angle, self.extent)
            transform(vol, u, A)
            return vol
        frame = frames(n[None])[0]
        if flange and mark and j.group == "main" and self.p.name == "zeong":
            normal = frame.T @ mark["axis"]
            vol = exit_cone(mark["radius_m"], normal, half_angle=self.angle, length=self.extent)
        else:
            vol = self.funnels[i]
        if flange and mark:
            x = x + mark.get("exit_extension_m", 0.0) * np.asarray(j.axis) if j.group == "sole" else x
        transform(vol, u + A @ x, A @ frame)
        return vol


def fired(series):
    """Both endpoints of each nonzero, held throttle interval."""
    active = series > 1e-7
    active[-1] = False
    active[1:] |= active[:-1].copy()
    return active


class Audit:
    """Record the first hit and the number of affected samples per pair."""

    def __init__(self, t=None):
        self.incidents = {}
        self.checks = {}
        self.t = 0.0
        self.exposure = Exposure(t) if t is not None else None

    def hit(self, category, key, collision):
        self.checks[category] = self.checks.get(category, 0) + 1
        if collision:
            record = self.incidents.setdefault(category + "/" + key, dict(first_s=self.t, samples=0))
            record.update(last_s=self.t, samples=record["samples"] + 1)
        return collision

    def summary(self):
        return dict(
            checks=self.checks,
            hits=self.incidents,
            **({"exposure": self.exposure.report()} if self.exposure else {}),
            first_hit_s=min((r["first_s"] for r in self.incidents.values()), default=None),
        )


class HullExhaust:
    """Coordinates in the hull frame. Always check the emitter's own shell."""

    def __init__(self, p, z, objects, ids=(), angle=5.0):
        self.streams = Streams(p, angle)
        self.core = Streams(p, min(angle, CORE_DEG))
        self.objects = objects
        self.p = p
        self.n = np.array([j.axis for j in p.ports], float)
        self.x = np.array([j.pos for j in p.ports], float)
        self.z = z
        self.ids = list(ids)
        self.active = fired(z["u"])
        if self.active.shape[1] != len(p.ports):
            raise ValueError("Thrust history does not match carrier")
        if bool(len(self.ids)) != ("gimbal" in z):
            raise ValueError("Steering data mismatch")
        self.registered = np.array([j.name in self.streams.marks for j in p.ports])
        self.visits = {}
        self.cache = {}
        self.pose = fk(p.joints, z["qpos"][:, 7:])
        self.rigid = {
            j
            for j, (v, A) in self.pose.items()
            if not np.ptp(v, axis=0).any() and not np.ptp(A, axis=0).any()
        }
        self.housing = {p.ports[i].name for i in self.streams.steer}
        self.dynamic = self.housing if self.ids else set()
        self.rigid |= self.housing - self.dynamic
        self.link = {j: (x[0], R[0]) for j, (x, R) in self.pose.items() if j in self.rigid}
        for j in objects.keys() & self.link.keys():
            transform(objects[j], *self.link[j])
        self.mobile = objects.keys() & (self.pose.keys() - self.rigid)
        self.streams.replace_shells(objects, self.n)

    def step(self, i):
        if self.ids:
            self.n[self.ids] = self.z["gimbal"][i]
            self.x[self.ids] = self.z["lip"][i]
            self.streams.replace_shells(self.objects, self.n)
        for link in self.mobile:
            x, A = self.pose[link]
            self.link[link] = x[i], A[i]
            transform(self.objects[link], x[i], A[i])
        self.objects.move(self.link)

    def audit(self, i, log, *, registered_only=False):
        self.step(i)
        active = self.active[i]
        if registered_only:
            active = active & self.registered
        for k in np.flatnonzero(active):
            p = self.p.ports[k]
            reg = self.registered[k]
            fixed = p.link in self.rigid and k not in self.ids
            if fixed and k in self.visits:
                volume = self.visits[k]
            else:
                volume = self.streams.jet(k, self.n[k], self.x[k], self.link[p.link])
                if fixed:
                    self.visits[k] = volume
            category = "measured" if reg else "supplement"
            for name, o in self.objects.items():
                if fixed and name in self.rigid:
                    key = (k, name)
                    if key not in self.cache:
                        self.cache[key] = hits(volume, o)
                    hit = self.cache[key]
                else:
                    hit = hits(volume, o)
                if log.hit(category, p.name + "/" + name, hit) and log.exposure is not None:
                    if fixed and name in self.rigid and (k, name, "core") in self.cache:
                        inner = self.cache[k, name, "core"]
                    else:
                        core = self.core.jet(k, self.n[k], self.x[k], self.link[p.link])
                        inner = hits(core, o)
                        if fixed and name in self.rigid:
                            self.cache[k, name, "core"] = inner
                    log.exposure.touch(
                        p.name,
                        str(name),
                        i,
                        self.z["u"][:, k],
                        p.limit,
                        core=inner,
                        protected=name.startswith("line_"),
                    )


def replay(plant, mesh, z, ids):
    """Audit one full vehicle flight at the recorded integration rate."""
    objects = skins(mesh, plant, split=True)
    engine = HullExhaust(plant, z, objects, ids)
    log = Audit(z["t"])
    for i, t in enumerate(z["t"]):
        log.t = float(t)
        engine.audit(i, log)
    return dict(
        frames=len(z["t"]),
        measured_clear=not any(pair.startswith("measured/") for pair in log.incidents),
        supplement_clear=not any(pair.startswith("supplement/") for pair in log.incidents),
        **log.summary(),
    )
