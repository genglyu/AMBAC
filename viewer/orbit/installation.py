"""Export the shared five-vehicle URDFs, inertias, steering and GLB faces for the browser."""

import argparse
import json
from base64 import b64encode
from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.build import compile_urdf
from ambac.twin.common import fk
from ambac.twin.condition import assemble as mount
from ambac.twin.control.economy.plant import assemble
from ambac.twin.design_data import ORDER
from ambac.twin.installed import ALLOWED, SURVEY, VERSION
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_aperture import Aperture
from ambac.twin.ms_module import CAP
from ambac.twin.ms_reel import Experiment
from ambac.twin.ms_scan import DEFAULT
from ambac.twin.ms_trim_mesh import mesh
from ambac.twin.ms_vector import BACKPACK, SIDE_GAIN, SIDE_SLOPE, MainDrive
from ambac.twin.outfit import CHOICES, SHIELD_KG, equipment
from ambac.twin.surfaces import attachments

from .calibration import MODELS, mechanical_tree, momentum


def same(left, right, name):
    if not np.allclose(left, right, atol=1e-8, rtol=1e-10):
        raise ValueError(f"Registration mismatch: {name}")


def encode(array, dtype):
    return b64encode(np.asarray(array, dtype=dtype).tobytes()).decode("ascii")


def armament(record, fixtures):
    key = record["name"]
    catalog = equipment(key)
    shapes = {}
    for label, (v, f) in attachments(MODELS, key).items():
        if len(v) >= 65536 or f.max() >= len(v) or f.min() < 0:
            raise ValueError("Unexpected weapon topology")
        shapes[label] = dict(vertices=encode(v, "<f4"), triangles=encode(f, "<u2"))
    record["visual"]["latest"]["equipment"] = {
        k: catalog[k] for k in ("wrist", "elbow", "wrist_m", "socket")
    }
    record["equipment"] = dict(**catalog, shapes=shapes)
    if key == "zaku":
        # The generic exercise envelope was centred around a hanging arm.
        # Include the calibrated shoulder pose inside the original URDF stops.
        arm = np.deg2rad(catalog["items"]["launcher"]["arm_deg"])
        record["bounds"][1][4:8] = np.maximum(record["bounds"][1][4:8], arm).tolist()
    if not fixtures:
        return
    record["equipped"] = []
    for item in CHOICES[key]:
        for shield in [True, False] if key == "rx78" else [False]:
            c = mount(key, loadout=item, left_shield_kg=SHIELD_KG if shield else None, physical=True)
            r = c.vehicle()
            for i, source_pose in enumerate([record["q0"], record["rest"], record["fixtures"][4]["q"]]):
                pose = source_pose.copy()
                if item == "launcher" and i < 2:
                    pose[4:8] = c.q[4:8].tolist()
                p, A = momentum(r.m, np.array(pose))
                record["equipped"].append(
                    dict(item=item, shield=shield, q=pose, mass=r.mass, com=p.tolist(), map=A.tolist())
                )


def shell(key, plant, links, ports):
    """Raw calibrated triangles, in the same moving frames as ms_aperture.skins."""
    v, faces, labels, lookup = mesh(MODELS, key)
    lookup = dict(lookup)
    for cap in plant.scan.get("armour", {}).values():
        lookup[cap["bone"]] = cap["link"]
    frames = list(links)
    for p in ports:
        if p["drive"] == "bell":
            lookup[p["bone"]] = p["name"]
            frames.append(p["name"])
    if key in CHOICES:
        for bone in equipment(key)["wrist_bones"]:
            if lookup[bone] != "fore_r":
                raise ValueError("Changed right-wrist mesh")
            lookup[bone] = "wrist_r"
        frames.append("wrist_r")
    pose = fk(plant.joints, plant.q * 0)
    origins = np.array([pose[n][0] if n in pose else np.zeros(3) for n in frames])
    if "wrist_r" in frames:
        origins[frames.index("wrist_r")] = pose["fore_r"][0] + equipment(key)["wrist_m"]
    bodies = np.array([frames.index(lookup[b]) for b in labels])
    if len(v) >= 65536 or len(frames) > 255:
        raise ValueError("Unexpected mesh topology")
    return dict(
        frames=frames,
        boxes=[plant.parts.get(link, []) for link in frames],
        vertices=encode(v - origins[bodies], "<f4"),
        triangles=encode(faces, "<u2"),
        bodies=encode(bodies, "u1"),
    )


def steering(d, key, i, j, m):
    if m.get("independent"):
        if key != "zeong" or not j.name.startswith("hand_") or j.limit != CAP:
            raise ValueError("Unrecognised auxiliary supply")
        cfg = Experiment()
        return dict(drive="hand", cone=cfg.gimbal, speed=cfg.slew, spread=cfg.spread)
    if not d or i not in d.ids:
        return dict(drive="fixed")
    w = list(d.ids).index(i)
    data = dict(cone=float(d.half[w]), speed=float(np.rad2deg(d.rate[w])))
    if key in BACKPACK:
        return dict(
            drive="bell",
            pivot=m["pivot_m"],
            pitchMin=BACKPACK[key],
            sideSlope=SIDE_SLOPE,
            sideGain=SIDE_GAIN,
            **data,
        )
    if m.get("rear"):
        raise ValueError("A stowed housing cannot be used as a deployed nozzle")
    if w in d.pitch:
        a = d.fan_axes[w]
        end = np.max(np.arctan2(a[:, 0], a[:, 2]) - d.zero[w])
        return dict(drive="pitch", pitchMax=float(np.rad2deg(end)), **data)
    return dict(drive="skirt", **data)


def roster(plant, rig, drive, key):
    marks = {m["name"]: m for m in plant.registration}
    if len(marks) != len(plant.registration):
        raise ValueError("Duplicate physical opening")
    links = [rig.m.body(i).name for i in range(1, rig.m.nbody)]
    installed = []
    for i, j in enumerate(plant.ports):
        name = j.name
        if name not in marks:
            continue
        m = marks[name]
        if m["link"] != j.link or not j.source.startswith("GLB"):
            raise ValueError(f"Unsurveyed mount: {name}")
        same(j.pos, m["local_m"], name)
        same(j.axis, m["axis"], name)
        # The URDF foot site may be shifted along its axis, through a proxy
        # box. Use the GLB flange for the plume, retaining the same line of action.
        lip = np.array(j.pos) + np.array(j.axis) * m.get("exit_extension_m", 0)
        same(lip, m["center_m"] - fk(plant.joints, plant.q * 0)[j.link][0], name)
        feed = "hand_" + name[-1] if m.get("independent") else j.group
        port = dict(
            name=name,
            link=links.index(j.link),
            mount=j.link,
            bone=m["bone"],
            offset=list(j.pos),
            lip=lip.tolist(),
            dir=list(j.axis),
            radius=m["radius_m"],
            cap=float(rig.caps[i]),
            feed=feed,
            aux=feed == "rcs",
            source=j.source,
            **steering(drive, key, i, j, m),
        )
        if m.get("format") == "rectangular":
            opening = Aperture(m)
            port.update(tangent=opening.basis[0].tolist(), half=opening.size.tolist())
        installed.append(port)
    names = [p["name"] for p in installed]
    if sorted(names) != sorted(ALLOWED[key].split()) or set(names) != marks.keys():
        raise ValueError(f"Changed {key} survey or occlusion: {names}")
    return installed, links


def verify_urdf(path, ports, source):
    """Check the same physical artifact loaded by the simulator."""
    pick = {p["name"]: p for p in ports}
    model = mj.MjModel.from_xml_string(compile_urdf(path))
    if model.nsite != len(pick) or model.nbody != source.nbody:
        raise ValueError("Changed URDF structure")
    for field in (
        "body_mass",
        "body_pos",
        "body_ipos",
        "body_inertia",
        "body_iquat",
        "jnt_range",
        "jnt_axis",
    ):
        same(getattr(model, field), getattr(source, field), field)
    for name, p in pick.items():
        site = model.site(name)
        if model.body(int(model.site_bodyid[site.id])).name != p["mount"]:
            raise ValueError(f"Wrong parent for {name}")
        same(site.pos, p["offset"], name)
        same(Rotation.from_quat(site.quat, scalar_first=True).apply([0, 0, 1]), p["dir"], name)
    return sha256(path.read_bytes()).hexdigest()


def installation(key, folder, *, fixtures=False):
    if sha256(DEFAULT.read_bytes()).hexdigest() != SURVEY:
        raise ValueError("MS survey changed, review named outlets before building")
    req, rig, check, _ = initial(key)
    plant = req.craft.plant
    drive = MainDrive(rig, req.nozzle_axes) if req.nozzle_axes else None
    ports, links = roster(plant, rig, drive, key)
    a = assemble((req, check, SimpleNamespace(rig=rig)))
    record = mechanical_tree(key, a, ports, fixtures=fixtures)
    # The same measured openings must be present on the registered visual rig.
    visual = record["visual"]
    marks = {m["name"]: m for m in visual["latest"]["marks"]}
    if set(marks) != set(ALLOWED[key].split()) | set(plant.data["inhibited"]):
        raise ValueError("Incompatible mesh inventory")
    for m in plant.registration:
        other = marks[m["name"]]
        if m["bone"] != other["bone"] or m["link"] != other["link"]:
            raise ValueError("Mesh binding mismatch")
        for field in ("center_m", "local_m", "axis", "pivot_m", "corners_m"):
            if field in m:
                same(m[field], other[field], m["name"])
    pose = record["q0"]
    if key in BACKPACK:
        # The flight-ready crouch remains the probe reference. F relaxes
        # both arms and bends both knees a little, with parallel soles.
        pose = np.deg2rad(
            [-3, 18 if key == "zaku" else 14, 0, 12] * 2 + [4, 4, 0, 8, -4, -4] * 2
        ).tolist()
    low, high = np.asarray(record["bounds"])
    if np.any(pose < low) or np.any(pose > high):
        raise ValueError(f"Relaxed pose exceeds stops: {key}")
    m = rig.m
    d = mj.MjData(m)
    d.qpos[7:] = pose
    mj.mj_forward(m, d)
    if d.ncon:
        raise ValueError(f"Initial contact: {key}")
    folder.mkdir(parents=True, exist_ok=True)
    checksum = verify_urdf(plant.base / (key + ".urdf"), ports, a.original.m)
    record.update(
        installation=VERSION,
        profile=plant.data["source_profile"],
        rest=pose,
        inhibited=plant.data["inhibited"],
        survey=SURVEY,
        skinHash=plant.data["glb_sha256"],
        urdfHash=checksum,
        shell=shell(key, plant, links, ports),
        hands=plant.data["independent_N"],
    )
    if key in CHOICES:
        armament(record, fixtures)
    return record


def build(output, folder, *, fixtures=False):
    vehicles = {key: installation(key, folder, fixtures=fixtures) for key in ORDER}
    data = dict(vehicles=vehicles, mujoco=mj.__version__, version=VERSION)
    output.parent.mkdir(exist_ok=True, parents=True)
    output.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")))
    report = {
        k: {
            a: v[a]
            for a in (
                "profile",
                "survey",
                "urdfHash",
                "skinHash",
                "mass",
                "supply",
                "manifold",
                "hands",
                "ports",
                "inhibited",
                "rest",
            )
        }
        for k, v in vehicles.items()
    }
    (folder / "mounts.json").write_text(
        json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2) + "\n"
    )
    print("Surveyed actuators", {k: len(v["ports"]) for k, v in vehicles.items()})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--fixtures", action="store_true")
    args = p.parse_args()
    build(args.output, args.output.parent / "rigs", fixtures=args.fixtures)


if __name__ == "__main__":
    main()
