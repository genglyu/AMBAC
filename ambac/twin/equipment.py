"""Retarget the analytical one-shot event to the supplied RX shell.

The detached illustration inherits a constant registration offset in the
plate frame. The box trajectory always remains available without this offset.
"""

import argparse
import json
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from . import OUT, ROOT, mechanical
from .common import G0, ISP, articulated, fk
from .export import add_animations, encoded, motion_tracks, read
from .guard import DIRECTORY, coverage
from .hands import GEAR, attachments, build, hands, skeleton
from .payload import FOLDER, Q0, Load, articulated_elbow, load_frames, with_roll
from .rig import appearance, native

STEP = 0.02


def ease(t):
    x = np.clip(t, 0.0, 1.0)
    return x**3 * (10.0 - 15.0 * x + 6.0 * x * x)


def pose(t, info, body, plate):
    """Visual closure fractions and the free plate in palm coordinates."""
    grip = ease((t - 0.04) / 0.69)
    left = grip.copy()
    mid = info["release_s"]
    if mid is not None:
        opening = min(0.5, mid - info["start_s"])
        left *= 1.0 - ease((t - mid + opening) / opening)
    joint = body[:, 7:]
    if joint.shape[1] == 20:
        joint = with_roll(joint)
    angles = np.column_stack([joint, hands(left, grip)])
    palm, offset = attachments()["shield"]
    root = Rotation.from_quat(body[:, 3:7], scalar_first=True)
    p, A = fk(skeleton(), angles)[palm]
    p = body[:, :3] + root.apply(p)
    A = root * Rotation.from_matrix(A)
    loc = np.tile(offset, (len(t), 1))
    rot = Rotation.identity(len(t)).as_quat(scalar_first=True)
    if mid is not None:
        i = int(np.argmin(abs(t - mid)))
        if abs(t[i] - mid) > 1.0e-7:
            raise ValueError("Release is missing from the sampling grid")
        S = Rotation.from_quat(plate[i:, 3:], scalar_first=True)
        delta = S[0].inv().apply(p[i] + A[i].apply(offset) - plate[i, :3])
        world = plate[i:, :3] + S.apply(delta)
        loc[i:] = A[i:].inv().apply(world - p[i:])
        rot[i:] = (A[i:].inv() * S * S[0].inv() * A[i]).as_quat(scalar_first=True)
    return np.column_stack([left, grip]), angles, np.column_stack([loc, rot])


def frames(info):
    stride = round(STEP / info["step_s"])
    source = DIRECTORY if "action_s" in info else FOLDER
    with np.load(source / (info["name"] + ".npz")) as z:
        f = {
            k: z[k][::stride]
            for k in ("t", "qpos", "shield", "twist", "retained_com", "qvel", "integrals", "u", "spin")
        }
    t, body, plate = f["t"], f["qpos"], f["shield"]
    grip, angles, local = pose(t, info, body, plate)
    center, axes, size = load_frames(f, Load())["shield"]
    faces = []
    for p, A in zip(center, axes, strict=True):
        mask = coverage(p, A, size)
        faces.append([mask[k]["percent"] for k in ("chest", "head", "waist")])
    # Keep the 20-axis interchange columns stable. Store the new roll
    # joint and instantaneous shadow percentages after all valve forces.
    if body.shape[1] == 28:
        body = np.delete(body, 11, axis=1)
    # The HTML holds the actual body and shield in addition to visual registration.
    replay = np.column_stack(
        [
            body,
            plate,
            local,
            f["retained_com"],
            f["qvel"][:, 3:6],
            f["twist"],
            f["spin"],
            f["integrals"][:, 9] / (ISP * G0),
            f["integrals"][:, 7] * 0.001,
            grip,
            f["u"],
            angles[:, 4],
            faces,
        ]
    )
    assert replay.shape[1] == 64 + f["u"].shape[1]
    return t, angles, replay


def export(output=GEAR):
    meta = build(output)
    info = read(FOLDER / "study.json")
    extra = read(DIRECTORY / "summary.json")
    info["cases"].update(extra["cases"])
    cases = {}
    clips = []
    for name, summary in info["cases"].items():
        t, angles, x = frames(summary)
        tracks = motion_tracks(x, angles, skeleton())
        tracks["shield", "translation"] = native(x[:, 34:37])
        tracks["shield", "rotation"] = x[:, [39, 40, 38, 37]]
        clips.append(("rx78_" + name, t, tracks))
        cases[name] = dict(
            meta=summary, step=STEP, shape=list(x.shape), raw=encoded(x.astype("<f4").tobytes())
        )
    # A GLB opened without a running player should already show both payloads.
    q = np.r_[with_roll(Q0), hands()]
    rest = motion_tracks(np.array([[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]]), q[None], skeleton())
    default = {k: v[0] for k, v in rest.items()}
    meta["ready_rad"] = {j.name: a for j, a in zip(skeleton(), q, strict=True)}
    (output / "hands.json").write_text(json.dumps(meta, indent=2, allow_nan=False) + "\n")
    file = output / "equipped.glb"
    skin = file.read_bytes()
    add_animations(file, file, clips, defaults=default)
    plant = mechanical.load("rx78")
    plant["links"]["fore_r"]["boxes"].append(info["pieces"][1])
    plant["joints"] = articulated(articulated_elbow())
    art = dict(appearance("rx78"), joints=meta["joints"][:21], rig_offset_rad=[0.0] * 21)
    data = dict(
        rigs=dict(rx78=dict(plant=plant, appearance=art, bin=encoded(skin))),
        cases=cases,
        hands=meta,
        targets=extra["targets"],
        scaling=extra["scaling"],
        plate=info["pieces"][0],
        sensitivity=info["sensitivity"],
        shoulder=read(OUT / "mobility/shoulder.json")
        if (OUT / "mobility/shoulder.json").is_file()
        else {},
    )
    return data


def html(path=OUT / "equipment.html"):
    with tempfile.TemporaryDirectory(prefix="ambac-equipment-") as folder:
        data = Path(folder) / "assets.json"
        data.write_text(json.dumps(export(), ensure_ascii=False, separators=(",", ":"), allow_nan=False))
        subprocess.run(
            ["node", str(ROOT / "viewer/twin/build.mjs"), str(data), str(path.resolve()), "equipment"],
            cwd=ROOT,
            check=True,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--glb-only", action="store_true")
    if parser.parse_args().glb_only:
        export()
    else:
        html()
