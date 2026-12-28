"""Decode the two local binary glTF scenes, including the RX bind transforms."""

import json
import struct
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from . import SOURCE

NAMES = {"rx78": "gundam-the-origin", "zaku": "red-zaku"}
TYPE = {5120: "i1", 5121: "u1", 5122: "<i2", 5123: "<u2", 5125: "<u4", 5126: "<f4"}
COUNT = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}


def transform(n):
    if "matrix" in n:
        return np.array(n["matrix"]).reshape(4, 4).T
    a = np.eye(4)
    a[:3, 3] = n.get("translation", [0, 0, 0])
    a[:3, :3] = Rotation.from_quat(n.get("rotation", [0, 0, 0, 1])).as_matrix() * n.get(
        "scale", [1, 1, 1]
    )
    return a


@dataclass
class Surface:
    p: np.ndarray
    n: np.ndarray
    uv: np.ndarray
    faces: np.ndarray
    material: int
    labels: np.ndarray | None = None

    def subset(self, rows):
        kept, idx = np.unique(self.faces[rows].ravel(), return_inverse=True)
        return Surface(
            self.p[kept],
            self.n[kept],
            self.uv[kept],
            idx.reshape(-1, 3).astype(np.uint32),
            self.material,
            None if self.labels is None else self.labels[kept],
        )


class Source:
    def __init__(self, key):
        name = NAMES[key]
        self.load(SOURCE / name / (name + ".glb"))

    def load(self, path):
        with path.open("rb") as f:
            magic, version, count, n, tag = struct.unpack("<4sIII4s", f.read(20))
            if (magic, version, tag) != (b"glTF", 2, b"JSON") or count != path.stat().st_size:
                raise ValueError("Bad GLB header")
            self.obj = d = json.loads(f.read(n))
            size, tag = struct.unpack("<I4s", f.read(8))
            self.bin = f.read(size)
            assert tag == b"BIN\0" and len(self.bin) == size
        self.parent = np.full(len(d["nodes"]), -1)
        self.world = np.zeros((len(self.parent), 4, 4))

        def walk(i, p):
            self.parent[i] = p
            n = d["nodes"][i]
            self.world[i] = (np.eye(4) if p < 0 else self.world[p]) @ transform(n)
            for child in n.get("children", []):
                walk(child, i)

        for i in d["scenes"][d.get("scene", 0)]["nodes"]:
            walk(i, -1)

    def array(self, i):
        a = self.obj["accessors"][i]
        v = self.obj["bufferViews"][a["bufferView"]]
        dt = np.dtype(TYPE[a["componentType"]])
        k = COUNT[a["type"]]
        offset = v.get("byteOffset", 0) + a.get("byteOffset", 0)
        data = np.ndarray(
            (a["count"], k),
            dtype=dt,
            buffer=self.bin,
            offset=offset,
            strides=(v.get("byteStride", k * dt.itemsize), dt.itemsize),
        )
        if a.get("normalized", False):
            data = data / np.iinfo(dt).max
        return data

    def image(self, i):
        v = self.obj["bufferViews"][self.obj["images"][i]["bufferView"]]
        start = v.get("byteOffset", 0)
        return self.bin[start : start + v["byteLength"]]

    def surfaces(self):
        for i, node in enumerate(self.obj["nodes"]):
            if "mesh" not in node:
                continue
            for prim in self.obj["meshes"][node["mesh"]]["primitives"]:
                attr = prim["attributes"]
                p = self.array(attr["POSITION"])
                normal = self.array(attr["NORMAL"])
                uv = self.array(attr["TEXCOORD_0"]) if "TEXCOORD_0" in attr else np.zeros((len(p), 2))
                f = self.array(prim["indices"]).reshape(-1, 3).astype("i4")
                labels = None
                if "skin" in node:
                    skin = self.obj["skins"][node["skin"]]
                    ids = np.array(skin["joints"])
                    bind = self.array(skin["inverseBindMatrices"]).reshape(-1, 4, 4).transpose(0, 2, 1)
                    joint = self.array(attr["JOINTS_0"])
                    weights = self.array(attr["WEIGHTS_0"]).astype(float)
                    if not np.allclose(weights.sum(1), 1, atol=1e-4):
                        raise ValueError("Invalid skin weights")
                    transforms = self.world[ids] @ bind
                    A = np.einsum("ijkm,ij->ikm", transforms[joint], weights / weights.sum(1)[:, None])
                    x = np.einsum("ijk,ik->ij", A[:, :3, :3], p) + A[:, :3, 3]
                    n = np.einsum("ijk,ik->ij", A[:, :3, :3], normal)
                    labels = ids[joint[np.arange(len(joint)), weights.argmax(1)]]
                else:
                    A = self.world[i]
                    x = p @ A[:3, :3].T + A[:3, 3]
                    n = normal @ A[:3, :3].T
                n /= np.maximum(1e-12, np.linalg.norm(n, axis=1))[:, None]
                yield Surface(x, n, uv, f, prim["material"], labels)
