"""Independently replay recovery cases and static attitude jet clearances."""

import json
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import fcl
import numpy as np

from .build import write
from .common import D2R, fk
from .condition import assemble
from .ms_aperture import Streams, hits, load_mesh, replay, skins, transform
from .ms_trim import OUT, SCREENED, variant_config
from .ms_vector import BACKPACK, SIDE_GAIN, SIDE_SLOPE, from_slope, turn_z
from .payload import Load, articulated_elbow
from .state_study import write_rows


@lru_cache(maxsize=5)
def mesh(path, k):
    return load_mesh(path, k)


def check(args):
    path, row = args
    key = row["key"]
    p = assemble(key + variant_config(key, row["variant"])[0]).plant
    d = OUT / row["id"]
    with np.load(d / "flight.npz") as data:
        z = {k: data[k] for k in ("t", "qpos", "u", "lip", "gimbal") if k in data}
    ids = json.loads((d / "feedback.json").read_text()).get("gimbal", {}).get("ids", [])
    raw = mesh(path, key)
    out = dict(id=row["id"], **replay(p, raw, z, ids))
    if row["variant"] in SCREENED:
        with np.load(d / "refined_mesh.npz") as fine:
            out["refined"] = replay(p, raw, dict(fine), ids)
        policy = "brief_ok" if row["variant"] == "brief" else "clear"
        out["both_pass"] = out["exposure"][policy] and out["refined"]["exposure"][policy]
    print(
        row["id"],
        out["measured_clear"],
        [k for k in out["hits"] if k.startswith("measured/")],
        flush=True,
    )
    write(d / "mesh.json", out)
    return out


def index_pose(path, name, *, zero=False):
    c = assemble(name)
    p = c.plant
    o = skins(mesh(path, p.name), p, split=True)
    pose = fk(p.joints, c.q * 0 if zero else c.q)
    for key in o.keys() & pose.keys():
        transform(o[key], *pose[key])
    o.move(pose)
    a = Streams(p)
    n = np.array([j.axis for j in p.ports])
    a.replace_shells(o, n)
    return p, o, pose, a, n


def openings(path, *, zero=False):
    """Survey the *raw* reference configuration even for inhibited ports."""
    for name in (
        "rx78_ms_grille",
        "rx78_ms_grille_cant",
        "zaku_ms",
        "zaku_ms_cant",
        "zaku_ms_outer",
        "zaku_ms_outer_cant",
        "ball_ms_crown",
        "oggo_ms_rcs",
        "oggo_ms_duct",
        "zeong_ms_wire",
    ):
        p, o, pose, a, n = index_pose(path, name, zero=zero)
        for k, j in enumerate(p.ports):
            if j.name not in a.marks or a.marks[j.name].get("independent"):
                continue
            v = a.jet(k, n[k], np.array(j.pos), pose[j.link])
            mark = a.marks[j.name]
            yield dict(
                vehicle=name,
                port=j.name,
                bone=mark["bone"],
                frame=j.link,
                installed_N=mark.get("installed_limit_N", j.limit),
                usable_cap_N=j.limit,
                inhibited=p.data.get("inhibited", {}).get(j.name, ""),
                collisions=" ".join(sorted(k for k, obj in o.items() if hits(v, obj))),
                extension_m=mark["exit_extension_m"],
                **{"centre_" + t: float(x) for t, x in zip("xyz", mark["center_m"], strict=True)},
                **{"reaction_" + t: float(x) for t, x in zip("xyz", n[k], strict=True)},
            )


def backpack(path, key):
    p, o, pose, a, n = index_pose(path, key + "_ms")
    low = np.tan(BACKPACK[key] * D2R)
    for side in "lr":
        j = a.groups["main_" + side]
        mark = a.marks["main_" + side]
        pivot = np.array(mark["pivot_m"])
        for pitch in np.arange(9.0, 15.01, 0.25):
            for lateral in np.arange(-12.0, 12.01, 0.25):
                slope = np.tan(np.array([pitch, lateral]) * D2R)
                n[j] = from_slope(slope)
                if np.arccos(n[j, 2]) / D2R > 15.000001:
                    continue
                a.replace_shells(o, n)
                x = pivot + turn_z(n[j], mark["center_m"] - pivot)
                vol = a.jet(j, n[j], x, pose["hull"])
                hit = " ".join(sorted(link for link, obj in o.items() if hits(vol, obj)))
                allowed = (
                    pitch >= BACKPACK[key]
                    and abs(slope[1]) <= SIDE_SLOPE + SIDE_GAIN * (slope[0] - low) + 1.0e-10
                )
                yield dict(
                    vehicle=key,
                    side=side,
                    pitch_deg=pitch,
                    side_deg=lateral,
                    allowed=bool(allowed),
                    hits=hit,
                )
        n[j] = p.ports[j].axis


def torso(path):
    p, o, pose, a, n = index_pose(path, "zeong_ms_wire")
    for s in "lr":
        for label in ("chest_", "back_"):
            j = a.groups[label + s]
            m = a.marks[label + s]
            base = np.arctan2(m["axis"][0], m["axis"][2])
            for offset in np.arange(-12.0 if m["rear"] else -15.0, 60.25 if m["rear"] else 15.25, 0.25):
                theta = base + offset * D2R
                n[j] = [np.sin(theta), 0.0, np.cos(theta)]
                a.replace_shells(o, n)
                vol = a.jet(j, n[j], np.array(p.ports[j].pos), pose["hull"])
                hit = " ".join(sorted(k for k, v in o.items() if hits(vol, v)))
                yield dict(
                    port=label + s,
                    neutral_deg=base / D2R,
                    command_deg=offset,
                    pitch_deg=theta / D2R,
                    hits=hit,
                    permitted=bool(offset >= 36.0 if m["rear"] else offset <= -12.5),
                )
            n[j] = m["axis"]


def shield_sweep(path):
    """The supplied RX mesh is unarmed. Add the separate existing box only
    to the line-of-sight diagnostic, never to the five-family flight runs.
    """
    p, o, _, a, n = index_pose(path, "rx78_ms_grille")
    piece = Load().pieces()[0]
    box = fcl.CollisionObject(fcl.Box(*piece["size"]))
    tree = articulated_elbow(p.joints)
    # Short sweeps in two independent directions and a two-axis grid with
    # the elbow flexed. Do not assume that a clear sightline proves reachability.
    poses = []
    for lift in range(0, 99, 2):
        poses.append(("lift", 0, lift, 0, 0, 0))
    for pitch in range(-80, 131, 5):
        poses.append(("pitch", pitch, 26, 0, 44, 0))
    for lift in (0, 20, 40, 60):
        for pitch in (0, 28, 60):
            for elbow in (44, 82, 112):
                for roll in range(-90, 91, 5):
                    poses.append(("guard", pitch, lift, 30, elbow, roll))
    for stage, pitch, lift, twist, elbow, roll in poses:
        q = np.r_[np.array([pitch, lift, twist, elbow, roll]) * D2R, p.q[4:]]
        pose = fk(tree, q)
        volumes = {}
        for label in ("fore", "aft"):
            j = a.groups["shoulder_" + label + "_l"]
            volumes[label] = a.jet(j, n[j], None, pose["upper_l"])
        for link in ("upper_l", "fore_l"):
            transform(o[link], *pose[link])
        x, A = pose["fore_l"]
        center = x + A @ piece["center"]
        transform(box, center, A)
        normal = A[:, 1]
        block = [k for k, v in o.items() if k != "fore_l" and hits(v, box)]
        arm = [
            label
            for label, v in volumes.items()
            if any(hits(v, o[key]) for key in ("upper_l", "fore_l"))
        ]
        shield = [label for label, v in volumes.items() if hits(v, box)]
        yield dict(
            stage=stage,
            pitch=pitch,
            lift=lift,
            twist=twist,
            elbow=elbow,
            roll=roll,
            arm_hits=" ".join(arm),
            shield_hits=" ".join(shield),
            shield_contact=" ".join(sorted(block)),
            shield_x=center[0],
            shield_y=center[1],
            shield_z=center[2],
            frontal_alignment=float(abs(normal[0])),
        )


def verify(path, workers):
    records = json.loads((OUT / "summary.json").read_text())
    with ProcessPoolExecutor(workers) as pool:
        result = list(pool.map(check, [(path, r) for r in records if r["passed"]]))
    write(OUT / "mesh.json", result)
    write_rows("openings", list(openings(path)), OUT)
    write_rows("openings_zero", list(openings(path, zero=True)), OUT)
    write_rows("torso", list(torso(path)), OUT)
    write_rows("shield", list(shield_sweep(path)), OUT)
    for key in BACKPACK:
        write_rows(key + "_fan", list(backpack(path, key)), OUT)
