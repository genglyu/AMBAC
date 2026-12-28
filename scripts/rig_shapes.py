"""Extract the basic lab's body-local MuJoCo geoms for its offline robot layers."""

import json
from pathlib import Path

import mujoco as mj

ROOT = Path(__file__).resolve().parents[1]
MODELS = dict(spatial="articulated", humanoid="vehicle", wheel="wheel", platform="platform")


def bodies(filename):
    model = mj.MjModel.from_xml_path(str(ROOT / "ambac" / (filename + ".xml")))
    out = [[] for _ in range(model.nbody - 1)]
    for i, body in enumerate(model.geom_bodyid):
        kind = mj.mjtGeom(model.geom_type[i]).name.removeprefix("mjGEOM_").lower()
        if body < 1 or kind not in ("sphere", "capsule", "cylinder", "box"):
            raise ValueError((filename, i, body, kind))
        out[body - 1].append(
            dict(
                kind=kind,
                pos=model.geom_pos[i].tolist(),
                quat=model.geom_quat[i].tolist(),
                half=model.geom_size[i].tolist(),
            )
        )
    return out


if __name__ == "__main__":
    data = {k: bodies(file) for k, file in MODELS.items()}
    (ROOT / "viewer/mechanical.json").write_text(json.dumps(data, separators=(",", ":")) + "\n")
