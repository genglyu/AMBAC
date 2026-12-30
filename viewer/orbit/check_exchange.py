"""Check the browser's actual transfer poses against the supplied GLB triangles.

Build --fixtures with viewer.orbit.installation, then run this module on
the exported JSON and a local scratch directory. No poses are prescribed
to the browser other than through its normal input and feedback.
"""

import argparse
import json
import subprocess
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.common import fk
from ambac.twin.installed import published
from ambac.twin.ms_aperture import hits, transform
from ambac.twin.ms_inputs import UNPACKED
from ambac.twin.ms_separation import shell
from ambac.twin.ms_trim_mesh import mesh
from ambac.twin.outfit import equipment
from ambac.twin.surfaces import attachments


def shells(p, kit):
    v, f, bones, lookup = mesh(UNPACKED, p.name)
    by_bone = dict(lookup)
    for cap in p.scan["armour"].values():
        by_bone[cap["bone"]] = cap["link"]
    for bone in kit["wrist_bones"]:
        if by_bone[bone] != "fore_r":
            raise ValueError("Wrist hierarchy changed")
        by_bone[bone] = "hand"
    rest = fk(p.joints, p.q * 0)
    rest["hand"] = (rest["fore_r"][0] + kit["wrist_m"], np.eye(3))
    labels = np.array([by_bone[i] for i in bones])
    blocks = {}
    for part in np.unique(labels):
        faces = f[(labels[f] == part).all(axis=1)]
        if len(faces):
            blocks[part] = shell(v, faces, rest[part][0])
    for name, (vertices, faces) in attachments(UNPACKED, p.name).items():
        blocks[name] = shell(vertices, faces, np.zeros(3))
    return blocks


def audit(p, kit, blocks, frames, *, exchange=True):
    points = fk(p.joints, np.asarray([f["q"] for f in frames]))
    wrist = np.array(kit["wrist_m"])
    lever = np.subtract(kit["anchor_m"], wrist)
    peak = 0.0
    collisions = {}
    empty = 0
    for i, frame in enumerate(frames):
        pose = {k: (x[i], r[i]) for k, (x, r) in points.items()}
        for name, (x, q) in {**frame["items"], "hand": frame["wrist"]}.items():
            pose[name] = (np.array(x), Rotation.from_quat(q).as_matrix())
        origin, basis = pose["hand"]
        fore, axis = pose["fore_r"]
        peak = max(peak, np.linalg.norm(origin - fore - axis @ wrist))
        if frame["hand"]:
            at = pose[frame["hand"]][0]
            peak = max(peak, np.linalg.norm(at - origin - basis @ lever))
        else:
            empty += 1
        for item in kit["order"]:
            if item != frame["hand"]:
                ref = kit["items"][item]
                point, axes = pose[item]
                peak = max(
                    peak, np.linalg.norm(point - ref["rack_m"]), np.linalg.norm(axes - ref["rack_axis"])
                )
        for label, target in blocks.items():
            if label in pose:
                transform(target, *pose[label])
        for item in kit["order"]:
            for name, art in blocks.items():
                # Intentional interface between a grip and the closed fingers,
                # and the hilt sliding inside its original retaining socket.
                if name in (item, "hand") or (item == "saber" and name == "socket"):
                    continue
                if hits(blocks[item], art):
                    key = item + "/" + name
                    collisions.setdefault(key, []).append(i)
        if "shield" in blocks and (not exchange or not frame["held"]):
            for name, art in blocks.items():
                # The installed forearm is the plate's mounting interface.
                if name == "shield" or (frame["held"] and name == "fore_l"):
                    continue
                if hits(blocks["shield"], art):
                    collisions.setdefault("shield/" + name, []).append(i)
    assert peak < 1.0e-6, peak
    if exchange:
        assert empty > 0
    return peak, {key: (min(v), max(v), len(v)) for key, v in collisions.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--saved", action="store_true")
    args = parser.parse_args()
    folder = args.output
    folder.mkdir(parents=True, exist_ok=True)
    if not args.saved:
        subprocess.run(["node", Path(__file__).with_suffix(".mjs"), args.models, folder], check=True)
    results = {}
    for key in ("rx78", "zaku"):
        p = published(key)
        kit = equipment(key)
        bodies = shells(p, kit)
        modes = ["quiet", "thrust", "roll", "relax", "demo"]
        if key == "rx78":
            modes += ["loose", "throw"]
        for mode in modes:
            path = folder / f"{key}-{mode}.json"
            for step, frames in enumerate(json.loads(path.read_text())):
                error, hits_ = audit(p, kit, bodies, frames)
                name = f"{path.stem}-{step}"
                print(name, len(frames), hits_)
                results[name] = dict(frames=len(frames), max_error=float(error), collisions=hits_)
    (folder / "audit.json").write_text(json.dumps(results, indent=2) + "\n")
    assert len(results) == 24 and all(not r["collisions"] for r in results.values())


if __name__ == "__main__":
    main()
