"""The registered shell and carried objects for additional exhaust checks.

The URDF contact proxies stay active. This second check also sees the exit
rim, armour, moving bell and louvres when the original meshes are present.
"""

from functools import lru_cache
from hashlib import sha256

import numpy as np

from .clearance import obj
from .common import fk
from .ms_aperture import Aperture, Streams, hits, skins, transform
from .ms_cargo import equipment as survey
from .ms_cargo import placed
from .ms_inputs import UNPACKED
from .ms_shield import registered
from .ms_trim_mesh import mesh
from .outfit import CHOICES, equipment


@lru_cache(maxsize=2)
def attachments(source, key):
    """Return vertices relative to the grip or plate COM, and the static right socket."""
    catalog = equipment(key)
    reg, raw = survey(source, key)
    if reg["sha256"] != catalog["sha256"]:
        raise ValueError("Changed weapons collection")
    pieces = {}
    for name in catalog["order"]:
        item = catalog["items"][name]
        if name == "saber":
            r = item["survey"]
            v, f, _, _ = mesh(source, key)
            n = r["count"]
            initial = v[r["first"] : r["first"] + n]
            for i, *p in r["samples"]:
                np.testing.assert_allclose(initial[i], p, atol=1e-7)
            index = f - r["first"]
            index = index[((index >= 0) & (index < n)).all(1)]
            moving = np.isin(np.arange(n), r["indices"])
            keep = moving[index].all(1)
            if keep.sum() != r["faces"] or (moving[index].any(1) != keep).any():
                raise ValueError("Broken hilt surface")
            # Reverse winding under the Y reflection. Retain all source
            # indices, so the original texture coordinates remain usable.
            right = initial * [1, -1, 1]
            local = (right - item["rack_m"]) @ item["rack_axis"]
            pieces[name] = (local, index[keep, ::-1])
            pieces["socket"] = (right, index[~keep, ::-1])
        else:
            o = raw[name]
            if name == "launcher":
                for i, point in item["landmarks"].items():
                    np.testing.assert_allclose(o.vertices[int(i)], point, atol=1e-8)
                pieces[name] = (o.vertices, o.faces)
            else:
                np.testing.assert_allclose(o.meta["held_m"], item["held_m"])
                np.testing.assert_allclose(o.meta["axis"], item["axis"])
                pieces[name] = (placed(o) - item["held_m"], o.faces)
    if key == "rx78":
        _, v, f = registered(source)
        pieces["shield"] = (v, f)
    return pieces


def available(plant):
    return plant.data.get("installation") and (UNPACKED / plant.scan["member"]).is_file()


class SurfaceGate:
    def __init__(self, craft, rig=None, source=UNPACKED):
        p = craft.plant
        path = source / p.scan["member"]
        if sha256(path.read_bytes()).hexdigest() != p.scan["sha256"]:
            raise ValueError("Changed mesh for the surveyed installation")
        self.rig = rig
        self.streams = streams = Streams(p)
        # The historical attached configuration had the hands closed.
        # Their measured rectangular openings move with their own forearm.
        for m in p.registration:
            if m.get("independent"):
                streams.rect[m["name"]] = Aperture(m, np.subtract(m["center_m"], m["local_m"]))
        v, f, labels, lookup = mesh(source, p.name)
        if "shoulder_carry" in p.data:
            arm = equipment(p.name)
            item = arm["items"]["launcher"]
            pivot = p.pivots["elbow_r"] + np.asarray(arm["wrist_m"])
            mask = np.isin(labels, item["wrist_bones"])
            v = v.copy()
            v[mask] = pivot + (v[mask] - pivot) @ np.asarray(item["wrist_rotation"]).T
        if craft.absent:
            selection = dict(lookup)
            for cap in p.scan.get("armour", {}).values():
                selection[cap["bone"]] = cap["link"]
            keep = np.array([selection[a] not in craft.absent for a in labels])
            f = f[keep[f].all(1)]
        self.shells = skins((v, f, labels, lookup), p, split=True)
        self.links = {p.model.body(i).name: i for i in range(1, p.model.nbody)}
        self.raw = np.array([j.axis for j in p.ports])
        self.rest = np.array([j.pos for j in p.ports])
        self.mounts = {}
        self.stowed = None
        key = p.name
        held = p.data.get("loadout")
        if key in CHOICES and (held or craft.left_shield_kg or craft.right_hand):
            spec = equipment(key)
            solids = attachments(source, key)
            for name, (xyz, faces) in solids.items():
                if name == "shield":
                    if not craft.left_shield_kg:
                        continue
                    link, offset = "fore_l", spec["items"][name]["held_m"]
                elif name == "socket":
                    if not held:
                        continue
                    link, offset = "hull", np.zeros(3)
                elif held == name or (craft.right_hand and craft.right_hand["item"] == name):
                    item = spec["items"][name]
                    link, offset = "fore_r", item["held_m"]
                    if "held_axis" in item:
                        xyz = xyz @ np.asarray(item["held_axis"]).T
                elif held:
                    item = spec["items"][name]
                    link, offset = "hull", item["rack_m"]
                    xyz = xyz @ np.array(item["rack_axis"]).T
                    self.stowed = name
                else:
                    continue
                self.shells[name] = obj(np.ascontiguousarray(xyz + offset), np.ascontiguousarray(faces))
                self.mounts[name] = link

    def shadow(self, d, which):
        r = self.rig
        pose = {k: (d.xpos[i], d.xmat[i].reshape(3, 3)) for k, i in self.links.items()}
        n, x = self.raw.copy(), self.rest.copy()
        if r.swivel:
            n[r.swivel.ids] = r.steering_axes
            x[r.swivel.ids] = r.swivel.sites(r.steering_axes)
        return self.test(pose, n, x, which)

    def test(self, pose, n, x, which):
        e, o = self.streams, self.shells
        for key in o.keys() & pose.keys():
            transform(o[key], *pose[key])
        for name, link in self.mounts.items():
            transform(o[name], *pose[link])
        o.move(pose)
        e.replace_shells(o, n)
        closed = np.zeros(len(n), bool)
        for i in np.flatnonzero(which):
            port = e.p.ports[i]
            plume = e.jet(i, n[i], x[i], pose[port.link])
            for group, shell in o.items():
                if port.group == "main" and self.stowed == "rifle" and group == "rifle":
                    continue
                if hits(plume, shell):
                    closed[i] = True
                    break
        return closed

    def replay(self, q, active, steering=None, sites=None):
        """Independent endpoint check from FK, including the actual hand apertures."""
        p = self.streams.p
        collisions = {}
        for i in np.flatnonzero(active.any(axis=1)):
            n, x = self.raw.copy(), self.rest.copy()
            for j, values in (steering or {}).items():
                n[j] = values[i]
            for j, values in (sites or {}).items():
                x[j] = values[i]
            closed = self.test(fk(p.joints, q[i]), n, x, active[i])
            for j in np.flatnonzero(closed):
                collisions.setdefault(p.ports[j].name + "/mesh", int(i))
        return collisions
