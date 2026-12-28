"""Pack the continuous exit and surface trials for offline inspection."""

import json
import subprocess
import tempfile
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from . import OUT, ROOT
from .asset import Source
from .build import write
from .clearance import VisualCheck
from .common import G0, ISP
from .export import add_animations, encoded, model, motion_tracks, nozzle_tracks, read
from .mechanical import load
from .rig import anchors, appearance, joints, retarget, visual_fk

DIR = OUT / "operations"
SEALED = (
    "arc",
    "mirror",
    "roll",
    "pitch",
    "dash",
    "flat",
    "arc45",
    "direct_60",
    "flip_60",
    "shift",
    "jump",
    "left",
    "right",
    "wide",
    "clear",
    "low",
    "high",
    "turn_now",
    "coast_120",
    "fire_120",
    "fire_088",
    "rx_gate",
    "pack_adapt",
    "pack_replay",
    "chest_adapt",
    "chest_replay",
    "waist_adapt",
    "waist_replay",
)


@lru_cache(maxsize=1)
def soles():
    """Convex hull of each skin sole, only for visual registration."""
    src = Source.__new__(Source)
    src.load(model("rx78"))
    local = {}
    for link in ("foot_l", "foot_r"):
        chunk = src.obj["meshes"][0]["primitives"]
        pts = (
            np.concatenate(
                [
                    src.array(p["attributes"]["POSITION"])[:, [2, 0, 1]]
                    for p in chunk
                    if p["extras"]["link"] == link
                ]
            )
            - anchors("rx78")[link]
        )
        local[link] = pts[ConvexHull(pts).vertices]
    return local


def registration(body, feet, height):
    """The rig and the plant have different shin lengths. Retarget the
    visual root near contact. The dynamics and COM telemetry stay intact.
    """
    root = Rotation.from_quat(body[:, 3:7], scalar_first=True).as_matrix()
    bones = visual_fk("rx78", body[:, 7:])
    foot = []
    low = []
    for key, pts in soles().items():
        p, A = bones[key]
        world = root @ A
        pivot = body[:, :3] + (root @ p[..., None])[..., 0]
        foot.append(pivot + world @ [0.4, 0.0, -1.60])
        low.append(pivot[:, 2] + (world[:, 2, :] @ pts.T).min(axis=1))
    offset = feet.reshape(-1, 2, 3).mean(axis=1) - np.mean(foot, axis=0)
    h = height.min(axis=1)
    offset[:, 2] = h - np.min(low, axis=0)
    weight = np.clip(1.0 - h / 0.50, 0.0, 1.0)
    return offset * (weight**2 * (3.0 - 2.0 * weight))[:, None]


def samples(folder, meta, caps):
    ground = folder == "surface"
    with np.load(DIR / folder / (meta["id"] + ".npz")) as f:
        raw_t = f["t"]
        stride = round((0.02 if ground else 0.04) / raw_t[1])
        ix = np.arange(0, len(raw_t), stride)
        if ix[-1] != len(raw_t) - 1:
            ix = np.r_[ix, len(raw_t) - 1]
        t = raw_t[ix]
        body, com, v, dq = (f[k][ix] for k in ("qpos", "com", "velocity", "qvel"))
        arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(f["com"], axis=0), axis=1))][ix]
        if ground:
            left, right, cop, feet, height = (
                f[k][ix] for k in ("force_l", "force_r", "cop", "feet", "lowest")
            )
            F = left + right
            # Full-rate force peaks are retained in the time bins used by
            # the chart. Instantaneous values use actual samples.
            N = f["force_l"][:, 2] + f["force_r"][:, 2]
            peaks = np.maximum.reduceat(N, ix)
            fuel = np.zeros(len(t))
            work = f["positive_work"][ix] * 0.001
            u = np.zeros((len(t), len(caps)))
            offset = registration(body, feet, height)
            extra = np.column_stack([left[:, 2], right[:, 2], cop, feet, height, peaks, offset])
            g = None
            meta.update(max_registration_m=float(np.linalg.norm(offset, axis=1).max()))
        else:
            F = f["force"][ix]
            integrals = f["integrals"][ix]
            fuel = integrals[:, 9] / (ISP * G0)
            work = integrals[:, 7] * 0.001
            u = f["u"][ix]
            g = f["gimbal"][ix]
            extra = g.reshape(len(t), -1)
            if folder == "depletion":
                R = Rotation.from_quat(body[:, 3:7], scalar_first=True)
                goal = Rotation.from_quat(f["r_cmd"][ix], scalar_first=True)
                error = np.rad2deg((R.inv() * goal).magnitude())
                shift = np.linalg.norm(f["virtual"][ix] - com, axis=1)
                extra = np.column_stack([extra, f["mass"][ix], error, shift])
        samples = np.column_stack([body, com, v, dq[:, 3:6], F, arc, fuel, work, u, extra, t])
        expected = 17 if ground else 3 * len(meta["gimbal"]["ids"]) + 3 * (folder == "depletion")
        assert samples.shape[1] == 43 + len(caps) + expected
        return t, samples, g


def layout_shells(name, meta):
    """Separate visual audit, using the rendered mounting offsets."""
    checker = VisualCheck(meta["key"])
    g = meta["gimbal"]
    with np.load(DIR / "layouts" / (name + ".npz")) as f:
        q = f["qpos"][:, 7:]
        u = f["u"]
        axes = f["gimbal"]
    body, plumes = {}, {}
    for i, x in enumerate(q):
        angles = {j: (np.asarray(g["nominal_axes"][l]), axes[i, l]) for l, j in enumerate(g["ids"])}
        contacts, hits = checker.at(x, np.nonzero(u[i] > 0.0001)[0], steering=angles)
        for pair in contacts:
            body.setdefault("/".join(pair), i)
        for nozzle, links in hits.items():
            for link in links:
                plumes.setdefault(nozzle + "/" + link, i)
    check = dict(
        samples=len(q), step_s=meta["step_s"], body=body, plume=plumes, passed=not (body or plumes)
    )
    if not check["passed"]:
        raise ValueError((name, check))
    return check


def package(path=OUT / "operations.html"):
    plant = load("rx78")
    art = appearance("rx78")
    caps = [v["limit"] for v in plant["ports"]]
    rigs = dict(rx78=dict(plant=plant, appearance=art, bin=encoded(model("rx78").read_bytes())))
    rigs["zaku"] = dict(
        plant=load("zaku"), appearance=appearance("zaku"), bin=encoded(model("zaku").read_bytes())
    )
    cases = {}
    skins = {}
    clips = {k: [] for k in rigs}
    analysis = {}
    for group in ["retreat", "surface", "depletion", "layouts"]:
        result = read(DIR / group / "summary.json")
        analysis[group] = {k: a for k, a in result.items() if k not in ("cases", "half_step")}
        for name, meta in result["cases"].items():
            fine = result["half_step"][name]
            meta["fine"] = {k: a for k, a in fine.items() if isinstance(a, (int, float, bool))}
            if group == "depletion":
                if any(
                    d["stable"] != (d["mode"] == "adapt") or not d["passed_geometry"]
                    for d in (meta, fine)
                ):
                    raise ValueError(name)
                reference = cases["arc"]["meta"]
                meta.update(
                    total_s=meta["cut_s"],
                    route_s=meta["cut_s"],
                    drift_s=2.0,
                    distance_goal_m=None,
                    rear_m=meta["final_rear_m"],
                    stages=[dict(key=s["key"], t_s=s["t_s"]) for s in reference["stages"]],
                    gimbal={
                        k: reference["gimbal"][k] for k in ("ids", "names", "nominal_axes", "limits")
                    },
                )
            elif not (meta["passed"] and fine["passed"]):
                raise ValueError(name)
            key = meta["key"] if group == "layouts" else "rx78"
            if group == "layouts":
                skins[name] = layout_shells(name, meta)
            t, x, g = samples(group, meta, meta.get("caps", caps))
            cases[name] = dict(
                group=group,
                meta=meta,
                step=float(t[1]),
                shape=list(x.shape),
                raw=encoded(x.astype("<f4").tobytes()),
            )
            if name in SEALED or key == "zaku":
                p = x[:, :27].copy()
                if group == "surface":
                    p[:, :3] += x[:, -4:-1]
                tracks = motion_tracks(p, retarget(key, p[:, 7:]), joints(key))
                if g is not None:
                    nozzle_tracks(key, tracks, meta["gimbal"], g)
                clips[key].append((key + "_" + name, t, tracks))
    write(DIR / "layouts" / "surface_check.json", skins)
    add_animations(model("rx78"), DIR / "operations.glb", clips["rx78"])
    add_animations(model("zaku"), DIR / "zaku_operations.glb", clips["zaku"])
    data = dict(rigs=rigs, cases=cases, analysis=analysis, caps=caps)
    with tempfile.TemporaryDirectory(prefix="ambac-ops-") as folder:
        f = Path(folder) / "data.json"
        f.write_text(json.dumps(data, ensure_ascii=False, separators=(",", ":"), allow_nan=False))
        subprocess.run(
            ["node", str(ROOT / "viewer/twin/build.mjs"), str(f), str(path.resolve()), "operations"],
            cwd=ROOT,
            check=True,
        )


if __name__ == "__main__":
    package()
