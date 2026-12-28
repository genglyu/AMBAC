"""Post-check each registered outlet on the five primary departure records.

The launch controller never consumes the GLBs. This optional diagnostic
replays actual firing intervals and gimbal vectors against the full mesh.
Report a hit at a raw lip and a hit at the proxy nozzle exit separately.
A vector deflection inside a rigid bell is a different engineering
hypothesis from a bell rotating with the plume.
"""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import fcl
import numpy as np
from scipy.spatial.transform import Rotation

from .clearance import frames, funnel, obj
from .common import fk
from .condition import assemble
from .design_data import ORDER
from .ms_audit import mesh_data
from .ms_inputs import models_at
from .ms_model import FOLDER, measurements
from .ms_trials import read
from .state_study import write_rows

BASE = FOLDER / "departures"


def exit_cone(radius, normal, *, n=32, half_angle=5.0, length=34.0):
    """Intersect an extended circular cone with the *flange* half space.

    Coordinates use +Z for reaction and -Z for exhaust. The polygon is
    circumscribed. Intersect all its side generators with one oblique
    plane 32 mm downstream of the lip. Each side remains planar. This
    also adds the small downstream wedge missed by a transverse start
    disk on the far side of a deflected jet. No triangles are removed.
    """
    angle = np.arange(n) * 2 * np.pi / n
    rim = np.column_stack((np.cos(angle), np.sin(angle))) / np.cos(np.pi / n)
    slope = np.tan(np.deg2rad(half_angle))
    projection = rim @ normal[:2]
    denominator = normal[2] - slope * projection
    if denominator.min() <= 0.0:
        raise ValueError("Deflection crosses the flange plane")
    h = (0.032 + radius * projection) / denominator
    front = np.column_stack((rim * (radius + slope * h[:, None]), -h))
    back = np.column_stack((rim * (radius + slope * length), np.full(n, -length)))
    if max(abs(front @ normal + 0.032)) > 1.0e-9 or min(radius + slope * h) <= 0.0 or max(h) >= length:
        raise ArithmeticError("Invalid exit section")
    faces = [list(range(n)), list(reversed(range(n, 2 * n)))]
    for j in range(n):
        b = (j + 1) % n
        faces.append([j, j + n, b + n, b])
    encoded = [k for face in faces for k in (len(face), *face)]
    return fcl.CollisionObject(fcl.Convex(np.vstack([front, back]), len(faces), encoded))


def setup(key, path):
    plan = read(BASE / (key + ".json"))
    ids = plan["primary"]["gimbal"]["ids"]
    p = assemble(plan["plan"]["vehicle"]).plant
    v, f, labels, lookup = mesh_data(path, key)
    if p.cant:
        # Apply the actual static preparation about the surveyed GLB pivot.
        for mark in p.registration:
            if not mark["name"].startswith("main_"):
                continue
            selected = labels == mark["bone"]
            pivot = np.array(mark["pivot_m"])
            v[selected] = pivot + Rotation.from_euler("Y", p.cant, degrees=True).apply(
                v[selected] - pivot
            )
    with np.load(BASE / (key + ".npz")) as z:
        t = z["t"]
        u = z["u"]
        q = z["qpos"][:, 7:]
        gimbal = z["gimbal"]
    poses = fk(p.joints, q)
    rest = fk(p.joints, p.q * 0)
    groups = {}
    for link in set(lookup.values()):
        idx = np.flatnonzero(np.isin(labels, [b for b, L in lookup.items() if L == link]))
        if len(idx):
            groups[link] = (idx, v[idx] - rest[link][0])
    ports = []
    for mark in p.registration:
        if mark.get("independent"):
            continue
        j = plan["plan"]["port_names"].index(mark["name"])
        jet = p.ports[j]
        assert jet.name == mark["name"]
        x, A = poses[jet.link]
        points = x + A @ jet.pos
        directions = gimbal[:, ids.index(j)] if j in ids else np.tile(jet.axis, (len(t), 1))
        frame = frames(np.einsum("nij,nj->ni", A, directions))
        live = u[:, j] > 1.0e-7
        live[1:] |= live[:-1].copy()
        norm = A @ jet.axis
        lip = points + mark["exit_extension_m"] * norm
        loc = {"site": points, "flange": lip}
        if mark["exit_extension_m"] > 1e-7:
            loc["lip"] = lip
        for which, xyz in loc.items():
            base = dict(
                key=key,
                name=jet.name,
                kind=jet.group,
                test=which,
                bone=mark["bone"],
                step_s=float(t[1] - t[0]),
                samples=len(t),
                fired=int(live.sum()),
                impulse_Ns=float(u[:, j].sum() * (t[1] - t[0])),
                hits=0,
                other_hits=0,
                first_s=None,
                other_first_s=None,
                hit_bones=set(),
                hit_links=set(),
            )
            cut = np.einsum("nji,nj->ni", frame, norm) if which == "flange" else None
            ports.append(
                (base, xyz, frame, live, funnel(jet.radius_m, 5, n=32, solid=True), cut, jet.radius_m)
            )
    return v, f, labels, lookup, ports, t, q, poses, groups


def sweep(key, path):
    vertices, faces, labels, lookup, ports, t, q, poses, groups = setup(key, path)
    previous = None
    posed = vertices.copy()
    request = fcl.CollisionRequest(num_max_contacts=20000, enable_contact=True)
    for i in range(len(t)):
        if not any(port[3][i] for port in ports):
            continue
        # Rebuild any triangles spanning multiple bones as well. Round-off
        # smaller than 1e-11 rad has a sub-nanometre effect over these links.
        if previous is None or np.max(abs(q[i] - previous)) > 1e-11:
            for link, (idx, local) in groups.items():
                x, A = poses[link]
                posed[idx] = x[i] + local @ A[i].T
            model = obj(posed, faces)
            previous = q[i].copy()
        for item, positions, axes, eligible, cone, cut, radius in ports:
            if not eligible[i]:
                continue
            if cut is not None:
                cone = exit_cone(radius, cut[i])
            cone.setTransform(fcl.Transform(axes[i].copy(), positions[i].copy()))
            hit = fcl.CollisionResult()
            if not fcl.collide(model, cone, request, hit):
                continue
            bones = set()
            for pt in hit.contacts:
                tri = pt.b1 if pt.b1 >= 0 else pt.b2
                if tri < 0:
                    raise ArithmeticError("No mesh face in narrow-phase response")
                bones.update(labels[faces[tri]])
            item["hit_bones"].update(bones)
            item["hit_links"].update(lookup[b] for b in bones)
            item["hits"] += 1
            if item["first_s"] is None:
                item["first_s"] = float(t[i])
            if bones - {item["bone"]}:
                item["other_hits"] += 1
                if item["other_first_s"] is None:
                    item["other_first_s"] = float(t[i])
    for item, *_ in ports:
        item["hit_bones"] = " ".join(map(str, sorted(item["hit_bones"])))
        item["hit_links"] = " ".join(sorted(item["hit_links"]))
        yield item


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path)
    a = p.parse_args()
    rows = []
    with models_at(a.archive) as archive, TemporaryDirectory() as tmp:
        for key in ORDER:
            path = Path(tmp) / (key + ".glb")
            path.write_bytes(archive.read(measurements()["models"][key]["member"]))
            for row in sweep(key, path):
                print(
                    row["key"],
                    row["name"],
                    row["test"],
                    row["fired"],
                    row["hits"],
                    row["other_hits"],
                    row["hit_links"],
                    flush=True,
                )
                rows.append(row)
    write_rows("exhaust", rows, BASE)


if __name__ == "__main__":
    main()
