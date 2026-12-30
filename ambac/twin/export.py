"""Export rigged animation clips and self-contained local Three.js replays."""

import argparse
import base64
import json
import struct
import subprocess
import tempfile
import zlib
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from . import OUT, ROOT, VEHICLES
from .asset import Source
from .common import G0, ISP
from .installed import VERSION, published, visual_binding
from .mechanical import load
from .ms_inputs import UNPACKED
from .rig import appearance, joints, native, retarget
from .strategy import DIR
from .study import FLIGHTS


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def model(key):
    return OUT / key / ("preview.glb" if key == "zaku" else "rigged.glb")


def encoded(a):
    return base64.b64encode(a).decode("ascii")


def frames(path):
    d = read(path.with_suffix(".json"))
    if d.get("installation") not in (None, "reference-layout"):
        p = published(d["key"])
        if (
            d["installation"] != VERSION
            or d.get("urdf_sha256") != p.data["urdf_sha256"]
            or d.get("survey_sha256") != p.data["survey_sha256"]
            or d["ports"] != [j.name for j in p.ports]
        ):
            raise ValueError("Incompatible surveyed flight recording")
    step = 0.01 if d["transfer_s"] == 0 and d["total_s"] < 2 else 0.04
    stride = round(step / d["step_s"])
    with np.load(path) as f:
        p, v, force, integrals, com, velocity, u, arc = (
            f[k][::stride] for k in ["qpos", "qvel", "force", "integrals", "com", "velocity", "u", "arc"]
        )
        if len(p) * stride - stride != len(f["t"]) - 1:
            raise AssertionError("Unaligned clip")
        gimbal = f["gimbal"][::stride].reshape(len(p), -1) if "gimbal" in f else None
    frame = np.column_stack(
        [
            p,
            com,
            velocity,
            v[:, 3:6],
            force,
            arc,
            integrals[:, 9] / (ISP * G0),
            integrals[:, 7] / 1000.0,
            u,
        ]
    )
    assert frame.shape[1] == 42 + len(d["caps"])
    if gimbal is not None:
        frame = np.column_stack([frame, gimbal])
    binary = zlib.compress(frame.astype("<f4").tobytes(), 6)
    return dict(meta=d, step=step, shape=list(frame.shape), raw=encoded(binary))


def add_animations(source, filename, clips, *, defaults=None):
    """Append local TRS tracks to an existing skin. Times are SI seconds."""
    base = Source.__new__(Source)
    base.load(source)
    info = base.obj
    buf = bytearray(base.bin)
    names = {n["name"]: i for i, n in enumerate(info["nodes"])}
    info["animations"] = []
    if defaults:
        for (bone, kind), value in defaults.items():
            info["nodes"][names[bone]][kind] = np.asarray(value).tolist()

    def add(a, typ):
        arr = np.asarray(a, "<f4")
        idx = len(info["bufferViews"])
        info["bufferViews"].append(dict(buffer=0, byteOffset=len(buf), byteLength=arr.nbytes))
        buf.extend(arr.tobytes())
        attr = dict(bufferView=idx, componentType=5126, count=len(arr), type=typ)
        if typ == "SCALAR":
            attr.update(min=[float(arr.min())], max=[float(arr.max())])
        info["accessors"].append(attr)
        return len(info["accessors"]) - 1

    for name, stamp, tracks in clips:
        times = add(stamp, "SCALAR")
        anim = dict(name=name, samplers=[], channels=[])
        for (bone, kind), data in tracks.items():
            a = np.asarray(data, float).copy()
            if len(a) != len(stamp) or not np.all(np.isfinite(a)):
                raise ValueError("Malformed animation")
            typ = "VEC3" if kind == "translation" else "VEC4"
            if typ == "VEC4":
                sign = np.cumprod(np.where((a[1:] * a[:-1]).sum(1) < 0.0, -1.0, 1.0))
                a[1:] *= sign[:, None]
            anim["channels"].append(
                dict(sampler=len(anim["samplers"]), target=dict(node=names[bone], path=kind))
            )
            anim["samplers"].append(dict(input=times, output=add(a, typ), interpolation="LINEAR"))

        info["animations"].append(anim)
    info["buffers"][0]["byteLength"] = len(buf)
    info["asset"]["generator"] = "AMBAC / retargeted simulation preview"
    data = json.dumps(info, ensure_ascii=False, separators=(",", ":")).encode()
    data += b" " * (-len(data) % 4)
    with filename.open("wb") as f:
        f.write(struct.pack("<4sIII4s", b"glTF", 2, 28 + len(data) + len(buf), len(data), b"JSON"))
        f.write(data)
        f.write(struct.pack("<I4s", len(buf), b"BIN\0"))
        f.write(buf)
    print(filename.name, filename.stat().st_size, len(info["animations"]), flush=True)


def motion_tracks(pose, angles, table):
    tracks = {("hull", "translation"): native(pose[:, :3]), ("hull", "rotation"): pose[:, [5, 6, 4, 3]]}
    for j, bone in enumerate(table):
        tracks[bone.link, "rotation"] = Rotation.from_rotvec(
            angles[:, j, None] * native(bone.axis)
        ).as_quat()
    return tracks


def nozzle_tracks(key, tracks, g, axes):
    ports = appearance(key)["ports"]
    for j, idx in enumerate(g["ids"]):
        actual = native(axes[:, j])
        nominal = native(g["nominal_axes"][j])
        n = native(ports[idx]["axis"])
        base = Rotation.align_vectors(n, [0.0, 0.0, 1.0])[0]
        delta = np.column_stack([np.cross(nominal, actual), 1.0 + actual @ nominal])
        tracks["jet_" + ports[idx]["name"], "rotation"] = (Rotation.from_quat(delta) * base).as_quat()


def flight_clips(key):
    """Use time-stamped orientation and translation from the rollout."""
    clips = [
        "range",
        "vector",
        "short",
        "arrival",
        "pure",
        "weave",
        "omni_deploy",
        "mixed_fast",
        "mixed_eco",
        "sequence",
    ]
    if key == "rx78":
        clips.extend(["flip", "flip_eco"])
    for kind in clips:
        name = key + "_" + kind
        with np.load(FLIGHTS / (name + ".npz")) as f:
            t = f["t"]
            every = round((0.01 if kind == "pure" else 0.04) / t[1])
            pose = f["qpos"][::every]
            tracks = motion_tracks(pose, retarget(key, pose[:, 7:]), joints(key))
            if "gimbal" in f:
                g = read(FLIGHTS / (name + ".json"))["gimbal"]
                nozzle_tracks(key, tracks, g, f["gimbal"][::every])
            yield name, t[::every], tracks


def export_glb(key):
    add_animations(model(key), OUT / key / "flight.glb", flight_clips(key))


def data(files=None):
    paths = list(files) if files is not None else sorted(FLIGHTS.glob("*.npz"))
    cases = {f.stem: frames(f) for f in paths}
    installed = {c["meta"]["key"] for c in cases.values() if c["meta"].get("installation") == VERSION}
    keys = sorted({c["meta"]["key"] for c in cases.values() if c["meta"].get("installation") != VERSION})
    shells = {}
    # The local planner can add surveyed trials to a page containing the
    # historical experiments. Keep two independent trees and two skin caches.
    if files is None and UNPACKED.is_dir():
        installed.update(VEHICLES)
    for key in sorted(installed):
        p = published(key)
        visual, blob = visual_binding(key, UNPACKED)
        if visual["member"] != p.scan["member"] or any(
            j["name"] != b.name or not np.allclose(j["origin"], b.origin) or j["axis"] != b.axis
            for j, b in zip(visual["joints"], p.joints, strict=True)
        ):
            raise ValueError("Incompatible surveyed joint frames")
        shells[VERSION + "/" + key] = dict(plant=p.data, appearance=visual, bin=encoded(blob))
    for key in keys:
        physical = load(key)
        surface = appearance(key)
        assert [j["name"] for j in physical["joints"]] == [j["name"] for j in surface["joints"]]
        assert [p["name"] for p in physical["ports"]] == [p["name"] for p in surface["ports"]]
        for c in cases.values():
            d = c["meta"]
            if (
                d["key"] == key
                and d.get("installation") != VERSION
                and d["ports"] != [p["name"] for p in physical["ports"]]
            ):
                raise ValueError("Incompatible reference flight recording")
        shells[key] = dict(plant=physical, appearance=surface, bin=encoded(model(key).read_bytes()))
    studies = {}
    for name in ("latency", "training", "slew_training", "slew_test", "transfer_test"):
        file = DIR / (name + ".json")
        if file.is_file():
            studies[name] = read(file)
    if files is None and (OUT / "authority.json").exists():
        studies["authority"] = [
            dict(
                key=r["key"],
                variant=r["variant"],
                pose=r["pose"],
                blocked=bool(r["blocked"]),
                radius=r["radius_kN"],
                axes=[x["kN"] for x in r["rays"] if np.count_nonzero(x["direction"]) == 1],
            )
            for r in read(OUT / "authority.json")["trials"]
            if r["pose"] in ("omni", "ready")
        ]
    return dict(rigs=shells, cases=cases, studies=studies)


def html(path=OUT / "index.html", files=None):
    with tempfile.TemporaryDirectory(prefix="ambac-replay-") as t:
        pack = Path(t) / "bundle.json"
        pack.write_text(
            json.dumps(data(files), separators=(",", ":"), ensure_ascii=False, allow_nan=False)
        )
        subprocess.run(
            ["node", str(ROOT / "viewer/twin/build.mjs"), str(pack), str(path.resolve())],
            check=True,
            cwd=ROOT,
        )


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("--only", choices=["html", "glb"])
    opts = a.parse_args()
    if opts.only != "html":
        for k in VEHICLES:
            export_glb(k)
    if opts.only != "glb":
        html()
