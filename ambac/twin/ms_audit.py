"""Cross-check measured sites, proxy geometry and initial states.

Optional skin diagnostic uses only the supplied archive, in a temporary
directory. Rigid retargeting of the dominant-weight triangles is deliberately
separate from the MuJoCo dynamics. No animation clips or textures are needed.
"""

import argparse
import hashlib
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import fcl
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .asset import Source
from .build import num
from .clearance import frames, funnel, obj
from .common import D2R, fk
from .condition import assemble
from .controller import Request
from .design_data import ORDER
from .ms_inputs import models_at
from .ms_model import FOLDER, PROFILES, Surveyed, measurements
from .ms_scan import PIVOTS, ROT
from .ms_trials import archive, load
from .state_study import write_rows


def contact_file(c, path):
    """A stand-alone physical MJCF that resets to the ready configuration.

    Compensate the joint reference in its parent frame. This changes only
    the reset posture. Position sensors, angular limits, FK and inertial
    properties retain the original absolute angle convention.
    """
    src = c.plant.model
    root = ET.fromstring(c.plant.xml)
    ref = {j.name: q for j, q in zip(c.table, c.q, strict=True)}
    if not src.npair:
        raise ValueError("A contact-enabled rig is required")
    for body in root.iter("body"):
        hinge = body.find("joint")
        if hinge is None:
            continue
        if hinge.get("type") != "hinge" or hinge.get("pos") or body.get("quat"):
            raise ValueError("Expected one hinge at the link origin")
        angle = ref[hinge.get("name")]
        axis = np.fromstring(hinge.get("axis"), sep=" ")
        body.set("quat", num(Rotation.from_rotvec(angle * axis).as_quat(scalar_first=True)))
        hinge.set("ref", str(float(angle)))
    ET.indent(root)
    content = ET.tostring(root, encoding="unicode")
    dst = mj.MjModel.from_xml_string(content)
    a, b = mj.MjData(src), mj.MjData(dst)
    np.testing.assert_allclose(b.qpos[7:], c.q, atol=1.0e-12)
    for q in [c.q, c.q + 0.03 * np.sin(np.arange(len(c.q))), c.q * 0]:
        for m, d in ((src, a), (dst, b)):
            d.qpos[7:] = q
            mj.mj_fwdPosition(m, d)
        for field in ("xpos", "xmat", "geom_xpos", "site_xpos", "site_xmat", "subtree_com"):
            np.testing.assert_allclose(getattr(a, field), getattr(b, field), atol=1.0e-7, rtol=1.0e-11)
        mass_a = np.empty((src.nv, src.nv))
        mass_b = np.empty_like(mass_a)
        mj.mj_fullM(src, a, mass_a)
        mj.mj_fullM(dst, b, mass_b)
        np.testing.assert_allclose(mass_a, mass_b, atol=1.0e-7, rtol=1.0e-11)
    path.write_text(content + "\n")


def geometry():
    for name, (key, mode) in PROFILES.items():
        p = Surveyed(key, mode).compile()
        c = assemble(name, physical=True)
        contact_file(c, p.base / "physical.xml")
        r = c.vehicle("native")
        x = r.at(c.q)
        if r.d.ncon:
            raise ArithmeticError(f"Initial collision at {name} ready")
        if not np.isclose(r.mass, p.gross, atol=1.0e-6, rtol=1.0e-10):
            raise ArithmeticError("Gross mass")
        clear = c.audit(c.q, r.usable)["plume"]
        z = r.at(0 * c.q)
        for row in p.registration:
            i = r.names.index(row["name"])
            # In the control with old limbs the flange position is relative
            # to the old ankle. The world position should differ by precisely
            # the difference between the new and old ankle centres.
            flange = np.array(row["center_m"])
            if not p.full and row["link"].startswith("foot_"):
                j = row["link"][-1]
                flange += r.d.body(row["link"]).xpos - p.pivots["ankle_" + j]
            if p.cant and r.main[i]:
                pivot = np.array(row["pivot_m"])
                flange = pivot + Rotation.from_euler("Y", p.cant, degrees=True).apply(flange - pivot)
            projected = z.r[i] + np.array(row["axis"]) * row["exit_extension_m"]
            err = np.linalg.norm(projected - flange)
            if err > 1.0e-5:
                raise ArithmeticError((name, i, err))
            yield dict(
                vehicle=name,
                port=row["name"],
                kind=r.groups[i],
                link=row["link"],
                bone=row["bone"],
                feature=row.get("candidate", row["name"]),
                limit_N=r.caps[i],
                **{
                    prefix + axis: value
                    for prefix, xyz in (
                        ("measured_m_", row["center_m"]),
                        ("site0_m_", z.r[i]),
                        ("reaction0_", z.n[i]),
                        ("ready_m_", x.r[i]),
                        ("ready_reaction_", x.n[i]),
                        ("arm_m_", x.r[i] - x.c),
                        ("moment_per_N_", x.B[3:, i]),
                    )
                    for axis, value in zip("xyz", xyz, strict=True)
                },
                extension_m=row["exit_extension_m"],
                rim_m=row["radius_m"],
                misregistration_m=err,
                ready_plume_hits=" ".join(
                    a.split("/")[1] for a in clear if a.split("/")[0] == row["name"]
                ),
            )


def installation():
    """Full valve ledger. Do not promote a supplemental site to a measured one."""
    for name in (*ORDER, *PROFILES):
        c = assemble(name)
        r = c.vehicle("native")
        x = r.at(c.q)
        registered = {v["name"]: v for v in getattr(c.plant, "registration", ())}
        off = c.audit(c.q, r.usable)["plume"]
        for i, p in enumerate(c.plant.ports):
            mark = registered.get(p.name, {})
            evidence = (
                "module"
                if mark.get("independent")
                else "candidate"
                if mark.get("candidate")
                else "rim"
                if mark
                else "reference"
                if name in ORDER
                else "supplement"
            )
            yield dict(
                vehicle=name,
                name=p.name,
                group=p.group,
                link=p.link,
                source=p.source,
                evidence=evidence,
                bone=mark.get("bone"),
                maximum_N=r.caps[i],
                shared_rcs_N=r.bank if r.aux[i] else None,
                available_at_rest=bool(r.usable[i]) and not any(a.startswith(p.name + "/") for a in off),
                **{
                    label + axis: value
                    for label, vec in (
                        ("local_m_", p.pos),
                        ("reaction_local_", p.axis),
                        ("ready_m_", x.r[i]),
                        ("reaction_ready_", x.n[i]),
                        ("moment_per_N_", x.B[3:, i]),
                    )
                    for value, axis in zip(vec, "xyz", strict=True)
                },
            )


def preflight():
    for item in archive():
        job = load(item, "matched").job
        for stage in ("initial", "calibrated"):
            profile = item["key"] + "_ms"
            if stage == "initial" and item["key"] == "rx78":
                profile += "_box"
            job["state"]["vehicle"] = profile
            # Only the archived unlocked joints carry measured angle
            # overrides. Use the same tree at rest to measure even those
            # configurations refused by Request.parse.
            c = assemble(profile, limbs=job["state"].get("limbs"), physical=True)
            m = c.plant.model
            d = mj.MjData(m)
            d.qpos[7:] = c.q
            for n, a in job["state"].get("joints", {}).items():
                if "angle_deg" in a:
                    d.joint(n).qpos[0] = D2R * a["angle_deg"]
            mj.mj_fwdPosition(m, d)
            depth = max([0.0] + [-x.dist for x in d.contact])
            pairs = sorted({"/".join(m.geom(i).name for i in x.geom) for x in d.contact})
            try:
                req = Request.parse(job, online=True)
                np.testing.assert_allclose(d.qpos[7:], req.craft.q, atol=1.0e-12)
            except ValueError as exc:
                reason = str(exc)
            else:
                reason = ""
            if bool(reason) != (depth > 0.02):
                raise ArithmeticError((reason, depth))
            yield dict(
                id=item["id"],
                stage=stage,
                vehicle=profile,
                pairs=" ".join(pairs),
                depth_mm=1000 * depth,
                admitted=not reason,
                reason=reason,
            )


def mesh_data(path, key):
    src = Source.__new__(Source)
    src.load(path)
    base = measurements()["models"][key]
    if hashlib.sha256(path.read_bytes()).hexdigest() != base["sha256"]:
        raise ValueError("Mesh differs from calibration")
    ids = {
        i: int(n["name"][5:])
        for i, n in enumerate(src.obj["nodes"])
        if n["name"].startswith("Bone_") and n["name"][5:].isdigit()
    }
    meshes = list(src.surfaces())
    faces = []
    count = 0
    for mesh in meshes:
        faces.append(mesh.faces + count)
        count += len(mesh.p)
    p = (np.vstack([m.p for m in meshes]) - base["origin_glb_m"]) @ ROT.T * base["scale"]
    labels = np.array([ids[i] for m in meshes for i in m.labels])
    # Apply the same rigid transform as the local browser viewer.
    for unit in base["mounts"].values():
        keep = labels == unit["bone"]
        p[keep] = p[keep] @ np.array(unit["rotation"]).T + unit["translation_m"]
    # Nearest assigned ancestor. Wrist and toe subassemblies are rigid in
    # the dynamics. Shoulder caps attached above the pitch bone stay on hull.
    link = {}
    for name, group in PIVOTS[key].items():
        for side, bone in zip("lr", group, strict=True):
            prefix = dict(
                shoulder="drum" if key == "oggo" else "upper",
                elbow="fore",
                hip="thigh",
                knee="shin",
                ankle="foot",
                spread="upper",
                wrist="fore",
            )[name]
            link[bone] = prefix + "_" + side
    lookup = {}
    for i, n in ids.items():
        while i >= 0 and ids.get(i) not in link:
            i = src.parent[i]
        lookup[n] = link.get(ids.get(i), "hull")
    return p, np.vstack(faces), labels, lookup


def transformed(mesh, p, q):
    v, faces, labels, lookup = mesh
    out = v.copy()
    start = fk(p.joints, 0 * q)
    posed = fk(p.joints, q)
    for i in np.unique(labels):
        link = lookup[i]
        a = labels == i
        out[a] = (v[a] - start[link][0]) @ posed[link][1].T + posed[link][0]
    return out, faces


def mesh_diagnostic(archive_path):
    cfg = measurements()
    with models_at(archive_path) as z, TemporaryDirectory() as tmp:
        for key in ORDER:
            base = cfg["models"][key]
            path = Path(tmp) / f"{key}.glb"
            path.write_bytes(z.read(base["member"]))
            mesh = mesh_data(path, key)
            c = assemble(key + "_ms")
            p = c.plant
            radii = {row["name"]: row for row in p.registration}
            at_zero = fk(p.joints, 0 * c.q)
            for pose, q in (("datum", 0 * c.q), ("ready", c.q)):
                verts, faces = transformed(mesh, p, q)
                shell = obj(verts, faces)
                tree = fk(p.joints, q)
                for port in p.ports:
                    if port.name not in radii:
                        continue
                    reg = radii[port.name]
                    origin, R = tree[port.link]
                    pos = (np.array(reg["center_m"]) - at_zero[port.link][0]) @ R.T + origin
                    steer = port.group == "main" and key in ("rx78", "zaku")
                    for beta in np.arange(0.0, 15.01, 0.25) if steer else [0.0]:
                        turn = Rotation.from_euler("Y", beta, degrees=True)
                        n = R @ turn.apply(port.axis)
                        cone = funnel(port.radius_m, 5, n=32, solid=True)
                        carry = shell
                        site = pos.copy()
                        if steer:
                            pivot = np.array(reg["pivot_m"])
                            site = pivot + turn.apply(pos - pivot)
                            v = verts.copy()
                            sel = mesh[2] == reg["bone"]
                            v[sel] = pivot + turn.apply(v[sel] - pivot)
                            carry = obj(v, faces)
                        cone.setTransform(fcl.Transform(frames(n[None])[0].copy(), site.copy()))
                        result = fcl.CollisionResult()
                        fcl.collide(
                            carry,
                            cone,
                            fcl.CollisionRequest(num_max_contacts=20000, enable_contact=True),
                            result,
                        )
                        bones = set()
                        for pt in result.contacts:
                            tri = pt.b1 if pt.b1 >= 0 else pt.b2
                            if tri < 0:
                                continue
                            bones.update(mesh[2][faces[tri]])
                        yield dict(
                            key=key,
                            pose=pose,
                            port=port.name,
                            feature=reg.get("candidate", port.name),
                            cant_deg=beta,
                            mesh_hit=bool(result.contacts),
                            bones=" ".join(map(str, sorted(bones))),
                            links=" ".join(sorted({mesh[3][b] for b in bones})),
                        )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path)
    a = p.parse_args()
    FOLDER.mkdir(exist_ok=True, parents=True)
    rows = list(geometry())
    write_rows("sites", rows, FOLDER)
    write_rows("valves", list(installation()), FOLDER)
    poses = list(preflight())
    write_rows("preflight", poses, FOLDER)
    print(
        len(rows),
        "site checks",
        [(r["id"], round(r["depth_mm"], 3)) for r in poses if not r["admitted"]],
    )
    if a.archive:
        rows = list(mesh_diagnostic(a.archive))
        write_rows("skin", rows, FOLDER)
        print(
            [
                (r["key"], r["port"], r["cant_deg"], r["links"])
                for r in rows
                if r["pose"] == "ready"
                and r["mesh_hit"]
                and r["port"].endswith("_l")
                and r["cant_deg"] % 2 == 0
            ]
        )


if __name__ == "__main__":
    main()
