"""Compare the matching model, skeleton and demonstration clip hierarchies.

Only record branch IDs and rotation statistics. No animation or skin is
included or retimed. The physical shoulder still has three controlled DOFs.
"""

import argparse
import hashlib
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from .asset import Source
from .build import write
from .common import D2R
from .ms_inputs import models_at
from .ms_model import measurements
from .ms_scan import ARMOUR, FILES
from .ms_trim import OUT


def channel(src, clip, node):
    target = next(
        e for e in clip["channels"] if e["target"]["node"] == node and e["target"]["path"] == "rotation"
    )
    sampler = clip["samplers"][target["sampler"]]
    if sampler["interpolation"] not in ("STEP", "LINEAR"):
        raise ValueError("Check quaternion tangent layout")
    times = src.array(sampler["input"]).ravel()
    R = Rotation.from_quat(src.array(sampler["output"]))
    bind = Rotation.from_quat(src.obj["nodes"][node].get("rotation", [0, 0, 0, 1]))
    local = R * bind.inv()
    angles = local.as_rotvec() / D2R
    return dict(
        keys=len(times),
        time_s=float(times[-1]),
        interpolation=sampler["interpolation"],
        from_first_deg=float((R * R[0].inv()).magnitude().max() / D2R),
        from_bind_deg=float(local.magnitude().max() / D2R),
        component_min_deg=angles.min(0).tolist(),
        component_max_deg=angles.max(0).tolist(),
    )


def survey(path):
    output = {}
    with models_at(path) as archive, TemporaryDirectory() as tmp:
        for key in ARMOUR:
            entry = measurements()["models"][key]
            branches = entry["armour"]
            result = output[key] = dict(shoulders=branches, members={}, clips={})
            ids = sorted({e[x] for e in branches.values() for x in ("parent", "upper", "bone")})
            if key == "zeong":
                ids.extend([33, 34])
            for section in ("models", "skeletons", "animations"):
                member = f"{section}/{FILES[key]}.glb"
                raw = archive.read(member)
                data = Path(tmp) / "section.glb"
                data.write_bytes(raw)
                src = Source.__new__(Source)
                src.load(data)
                nodes = src.obj["nodes"]
                by_id = {
                    int(n["name"][5:]): i
                    for i, n in enumerate(nodes)
                    if n.get("name", "").startswith("Bone_") and n["name"][5:].isdigit()
                }
                gaps = {}
                for side, e in branches.items():
                    upper, cap, parent = [by_id[e[k]] for k in ("upper", "bone", "parent")]
                    if src.parent[upper] != parent or src.parent[cap] != parent:
                        raise ValueError("Unexpected shoulder branch in " + member)
                    gaps[side] = float(
                        np.linalg.norm(src.world[upper, :3, 3] - src.world[cap, :3, 3]) * entry["scale"]
                    )
                world = src.world[[by_id[i] for i in ids]]
                if section == "models":
                    reference = world.copy()
                else:
                    np.testing.assert_allclose(world, reference, atol=1.0e-4, rtol=0.0)
                result["members"][member] = dict(
                    sha256=hashlib.sha256(raw).hexdigest(),
                    max_position_delta_m=float(
                        entry["scale"] * np.linalg.norm((world - reference)[:, :3, 3], axis=1).max()
                    ),
                    upper_to_shell_pivot_m=gaps,
                    checked_bones=ids,
                )
                if section == "animations":
                    for clip in src.obj["animations"]:
                        result["clips"][clip["name"]] = {
                            str(i): channel(src, clip, by_id[i]) for i in ids
                        }
    return output


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("archive", type=Path)
    args = cli.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    write(OUT / "branches.json", survey(args.archive))
