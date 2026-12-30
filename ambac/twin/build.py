"""Build mechanical GLB skins, URDFs and corresponding free-base MuJoCo models."""

import argparse
import hashlib
import json
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from . import OUT, SOURCE, VEHICLES, mechanical
from .asset import NAMES
from .binder import split
from .common import AUX_TOTAL_N, G0, ISP, LEG_N, MAIN_N, articulated
from .ports import array
from .rig import ATTRIBUTION, SCALE, anchors, compression, joints, offset
from .skin import reduced, write_obj, write_skin

element = ET.SubElement


def num(x):
    return " ".join(f"{y:.14g}" for y in x)


def write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n")


def urdf(key, blocks, ports, path, *, table=None, meshes=None, attachments=None):
    """Two separate URDF trees per layout. Only the analytical one has mass."""
    skin = blocks is None
    root = ET.Element("robot", name=key + ("_visual" if skin else ""))
    tree = table if table is not None else (joints(key) if skin else mechanical.joints())
    attachments = attachments or {}
    if skin:
        blocks = {k: {} for k in ("hull", *(j.link for j in tree), *attachments)}
        leaves = meshes if meshes is not None else anchors(key)
    else:
        ext = element(root, "mujoco")
        element(
            ext,
            "compiler",
            strippath="false",
            discardvisual="true",
            fusestatic="false",
            balanceinertia="false",
        )
    for name, block in blocks.items():
        link = element(root, "link", name=name)
        if skin:
            if name in leaves:
                vis = element(link, "visual", name=name + "_mesh")
                element(vis, "origin", xyz="0 0 0", rpy="0 0 0")
                element(element(vis, "geometry"), "mesh", filename=f"meshes/{name}.obj", scale="1 1 1")
            continue
        m = element(link, "inertial")
        element(m, "mass", value=str(block["mass"]))
        element(m, "origin", xyz=num(block["com"]), rpy="0 0 0")
        I = np.array(block["inertia"])
        element(
            m,
            "inertia",
            **{
                "i" + a + b: f"{I[i, j]:.14g}"
                for i, a in enumerate("xyz")
                for j, b in enumerate("xyz")
                if j >= i
            },
        )
        for i, box in enumerate(block["boxes"]):
            for typ in ["visual", "collision"]:
                c = element(link, typ, name=f"{typ}_{name}_{i}")
                rpy = "0 0 0"
                if "rotation" in box:
                    rpy = num(Rotation.from_matrix(box["rotation"]).as_euler("xyz"))
                element(c, "origin", xyz=num(box["center"]), rpy=rpy)
                element(element(c, "geometry"), "box", size=num(box["size"]))
    for j in tree:
        joint = element(root, "joint", name=j.name, type="revolute")
        element(joint, "parent", link=j.parent)
        element(joint, "child", link=j.link)
        element(joint, "origin", xyz=num(j.origin), rpy="0 0 0")
        element(joint, "axis", xyz=num(j.axis))
        lo, hi = j.range
        element(
            joint,
            "limit",
            lower=f"{lo:.14g}",
            upper=f"{hi:.14g}",
            effort=str(j.effort),
            velocity=str(j.speed),
        )
        element(joint, "dynamics", damping="0", friction="0")
    for name, (parent, mount_offset) in attachments.items():
        fixed = element(root, "joint", name="grip_" + name, type="fixed")
        element(fixed, "parent", link=parent)
        element(fixed, "child", link=name)
        element(fixed, "origin", xyz=num(mount_offset), rpy="0 0 0")
    for jet in ports:
        name = "jet_" + jet.name
        element(root, "link", name=name)
        fixed = element(root, "joint", name="mount_" + jet.name, type="fixed")
        element(fixed, "parent", link=jet.link)
        element(fixed, "child", link=name)
        # Choose a stable tangent frame even at the poles.
        x, y, z = jet.axis
        yaw = np.arctan2(y, x)
        pitch = np.arctan2(np.hypot(x, y), z)
        element(fixed, "origin", xyz=num(jet.pos), rpy=num([0, pitch, yaw]))
    ET.indent(root)
    path.write_text('<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n")


def compile_urdf(path):
    """Convert our URDF tree to MJCF. Parent/child, origin, limits, inertia,
    thrust-site frame and collision proxy all come from the actual URDF file.
    """
    u = ET.parse(path).getroot()
    root = ET.Element("mujoco", model=u.get("name"))
    element(root, "compiler", angle="radian", inertiafromgeom="false", fusestatic="false")
    opt = element(root, "option", gravity="0 0 0", integrator="RK4", timestep="0.01")
    element(opt, "flag", contact="disable")
    element(root, "statistic", extent="22")
    world = element(root, "worldbody")
    motors = element(root, "actuator")
    body = {}
    links = {v.get("name"): v for v in u.findall("link")}

    def add(name, parent, pos):
        body[name] = b = element(parent, "body", name=name, pos=pos)
        src = links[name]
        I = src.find("inertial/inertia")
        attrs = ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
        element(
            b,
            "inertial",
            pos=src.find("inertial/origin").get("xyz"),
            mass=src.find("inertial/mass").get("value"),
            fullinertia=" ".join(I.get(k) for k in attrs),
        )
        for c in src.findall("collision"):
            geom = element(
                b,
                "geom",
                type="box",
                name=c.get("name"),
                pos=c.find("origin").get("xyz"),
                size=num(np.fromstring(c.find("geometry/box").get("size"), sep=" ") * 0.5),
                rgba="0.18 0.65 0.65 .45",
            )
            rpy = np.fromstring(c.find("origin").get("rpy", "0 0 0"), sep=" ")
            if rpy.any():
                geom.set("quat", num(Rotation.from_euler("xyz", rpy).as_quat(scalar_first=True)))
        return b

    element(add("hull", world, "0 0 0"), "freejoint", name="base")
    for row in u.findall("joint"):
        parent = body[row.find("parent").get("link")]
        child = row.find("child").get("link")
        origin = row.find("origin")
        pos = origin.get("xyz")
        if row.get("type") == "fixed":
            xyz = np.fromstring(origin.get("rpy"), sep=" ")
            n = Rotation.from_euler("xyz", xyz).apply([0, 0, 1])
            element(
                parent, "site", name=child[4:], pos=pos, zaxis=num(n), size=".065", rgba="1 .5 .12 1"
            )
        else:
            link = add(child, parent, pos)
            name = row.get("name")
            limit = row.find("limit")
            element(
                link,
                "joint",
                name=name,
                type="hinge",
                axis=row.find("axis").get("xyz"),
                range=limit.get("lower") + " " + limit.get("upper"),
                limited="true",
            )
            eff = limit.get("effort")
            element(
                motors,
                "motor",
                joint=name,
                name=name,
                ctrllimited="true",
                ctrlrange="-" + eff + " " + eff,
            )
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"


def build_visual(key, output=OUT):
    folder = output / key
    folder.mkdir(exist_ok=True, parents=True)
    source, chunks, rings, assign, stats = split(key)
    ports = array(key, chunks, rings)
    lite = chunks if key == "rx78" else reduced(chunks)
    stats["preview_triangles"] = sum(len(s.faces) for s in lite.values())
    fname = SOURCE / NAMES[key] / (NAMES[key] + ".glb")
    write(folder / "binding.json", assign)
    write(
        folder / "appearance.json",
        dict(
            key=key,
            source=str(fname.relative_to(SOURCE)),
            sha256=hashlib.sha256(fname.read_bytes()).hexdigest(),
            author=ATTRIBUTION[key],
            license="CC BY 4.0",
            scale=SCALE[key],
            stats=stats,
            frame="X forward, Y left, Z up; metres; bind pose = zero; thrust = local +Z",
            joints=articulated(joints(key)),
            rig_offset_rad=offset(key).tolist(),
            inward_soft_limit_rad=compression(key),
            purpose="rendering and nozzle reference only",
            ports=[p.record() for p in ports],
            rims=rings,
        ),
    )
    write_skin(key, source, chunks, folder / "rigged.glb", ports)
    if key == "zaku":
        write_skin(key, source, lite, folder / "preview.glb", ports)
    write_obj(key, source, lite, folder / "meshes")
    urdf(key, None, ports, folder / (key + "_visual.urdf"))
    print(key, "visual", stats, flush=True)


def build_physics(key, output=OUT):
    folder = output / key
    folder.mkdir(exist_ok=True, parents=True)
    blocks = mechanical.blocks()
    ports = mechanical.layout(key)
    write(
        folder / "rig.json",
        dict(
            key=key,
            frame="X forward, Y left, Z up. SI. Zero is the straight pose. Site +Z is reaction.",
            purpose="common analytical plant, no mesh dependence",
            height_m=mechanical.HEIGHT,
            budgets=dict(
                main_per_side_N=MAIN_N, leg_per_side_N=LEG_N, rcs_total_N=AUX_TOTAL_N, isp_s=ISP, g0=G0
            ),
            joints=articulated(mechanical.joints()),
            links=blocks,
            ports=[p.record() for p in ports],
        ),
    )
    path = folder / (key + ".urdf")
    urdf(key, blocks, ports, path)
    xml = compile_urdf(path)
    (folder / (key + ".xml")).write_text(xml)
    m = mj.MjModel.from_xml_string(xml)
    print(key, "analytical", "DOF", m.nv, "sites", m.nsite, "kg", m.body_mass.sum(), flush=True)
    return m


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--vehicle", choices=VEHICLES)
    parts = ap.add_mutually_exclusive_group()
    parts.add_argument("--physics-only", action="store_true", help="Do not open any art assets")
    parts.add_argument("--visual-only", action="store_true")
    args = ap.parse_args()
    for k in [args.vehicle] if args.vehicle else VEHICLES:
        if not args.visual_only:
            build_physics(k)
        if not args.physics_only:
            build_visual(k)
