"""Export the real mechanical tree and an at-rest, force-balanced actuator envelope.

Visual skins are a separate input to the offline build. No solved animation
is embedded. Small numerical fixtures compare browser kinematics to MuJoCo.
"""

import argparse
import json
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation

from ambac.twin.common import G0
from ambac.twin.control.economy.plant import assemble, momentum
from ambac.twin.design_data import ORDER
from ambac.twin.ms_comparison import scenario
from scripts.conference.direct_records import case
from scripts.conference.media import ROOT

MODELS = ROOT / "assets/test-MS-models"
LABELS = dict(rx78="高达", zaku="扎古", ball="铁球", zeong="吉翁号", oggo="食人魔机动舱")


def authority(a):
    """Six pure moments, represented by a convex combination in the game."""
    r, idx = a.rig, a.ids
    caps = r.caps[idx]
    B = r.at(a.start).B[:, idx] * caps
    G = np.stack((caps * r.aux[idx] / r.bank, caps / (scenario(a.name)[2] * G0)))
    axes = []
    for direction in np.column_stack((np.eye(3), -np.eye(3))).T:
        x = np.r_[np.zeros(3), direction]
        result = linprog(
            np.r_[np.zeros(len(idx)), -1],
            np.c_[G, [0, 0]],
            [0.98, 0.98],
            np.c_[B, -x],
            np.zeros(6),
            bounds=[(0, 0.98)] * len(idx) + [(0, None)],
        )
        if not result.success or result.x[-1] <= 0:
            raise ArithmeticError("Test hardware must provide all signed axes")
        M = result.x[-1]
        # Remove arbitrary cancelling thrust in a degenerate maximum-moment solution.
        second = linprog(caps, G, [0.98, 0.98], B, x * M * 0.998, bounds=(0, 0.98))
        if not second.success:
            raise ArithmeticError("Force-balanced allocation failed")
        # Remove signed roundoff at closed valves before the final wrench check.
        levels = np.clip(second.x, 0, 0.98)
        if (
            not np.isfinite(levels).all()
            or np.max(abs(levels - second.x)) > 1e-10
            or np.max(G @ levels) > 0.98 + 1e-10
            or np.max(abs(B @ levels - x * M * 0.998)) > 1e-4
        ):
            raise ArithmeticError("Valve settings lost the requested pure moment")
        jets = caps * levels
        axes.append(dict(limit=M * 0.998, thrust=float(sum(jets)), valves=jets.tolist()))
    return axes


def record(key, *, fixtures=False):
    a = assemble(case(key, 8))
    r = a.original
    m = r.m
    data = json.loads((ROOT / "results/film/replay" / f"{key}.json").read_text())
    marks = data["latest"]["marks"]
    visual = {
        k: data[k]
        for k in (
            "model",
            "member",
            "scale",
            "origin",
            "mounts",
            "armour",
            "joints",
            "pose",
            "pivots",
            "cant",
        )
    }
    visual["latest"] = {"marks": marks}
    path = MODELS / data["member"]
    if sha256(path.read_bytes()).hexdigest() != data["hash"]:
        raise ValueError("Mismatch between skin and rig")
    if [j["name"] for j in data["joints"]] != [
        m.joint(j).name for j in range(1, m.njnt)
    ] or not np.allclose(data["pose"], a.start[: a.n]):
        raise ValueError("Mismatch between kinematic chains")
    parent = (m.body_parentid[1:] - 1).tolist()
    U = Rotation.from_quat(m.body_iquat[1:], scalar_first=True).as_matrix()
    tensors = U @ np.array([np.diag(j) for j in m.body_inertia[1:]]) @ U.transpose((0, 2, 1))
    home = a.start[: a.n]
    p, A = momentum(m, home)
    effective = np.maximum(10, np.linalg.norm(A[:, 3:], axis=0))
    # A deliberately conservative exercise envelope, not a collision certificate.
    width = np.deg2rad(38 if key in ("rx78", "zaku") else 36)
    bounds = np.vstack(
        (np.maximum(r.range[0] + 0.03, home - width), np.minimum(r.range[1] - 0.03, home + width))
    )
    if a.n == 20:
        for j in [1, 5, 9, 15]:
            bounds[0, j] = max(bounds[0, j], np.deg2rad(8 if j <= 5 else 3))
        for j in [2, 6, 10, 16, 12, 18]:
            bounds[:, j] = np.deg2rad([-12, 12])
    else:
        bounds[0, [1, 4]] = np.maximum(bounds[0, [1, 4]], np.deg2rad(-2))
    ports = []
    for k in a.ids:
        id = int(r.ids[k])
        u = Rotation.from_quat(m.site_quat[id], scalar_first=True).as_matrix()[:, 2]
        ports.append(
            dict(
                link=int(r.bodies[k]) - 1,
                offset=m.site_pos[id].tolist(),
                dir=u.tolist(),
                cap=float(r.caps[k]),
                aux=bool(r.aux[k]),
                name=r.names[k],
            )
        )
    records = dict(
        name=key,
        label=LABELS[key],
        visual=visual,
        bodyMass=m.body_mass[1:].tolist(),
        parent=parent,
        mass=r.mass,
        offset=m.body_ipos[1:].tolist(),
        tensor=tensors.tolist(),
        q0=home.tolist(),
        bounds=bounds.tolist(),
        maxRate=(0.81 * r.speed).tolist(),
        maxAccel=np.clip(0.55 * r.effort / effective, 0.7, 4.4).tolist(),
        ports=ports,
        moving=any(port["link"] != 0 for port in ports),
        manifold=float(r.bank),
        supply=float(scenario(key)[2] * G0),
        jets=authority(a),
        wheel=(a.scale * a.fraction).tolist(),
        wheelTorque=a.rig.effort[-3:].tolist(),
        referenceCOM=p.tolist(),
        referenceMap=A.tolist(),
    )
    for i, j in enumerate(visual["joints"]):
        if not np.allclose(j["axis"], m.jnt_axis[i + 1]) or not np.allclose(
            j["origin"], m.body_pos[i + 2]
        ):
            raise ValueError("Joint frame mismatch")
    if fixtures:
        rng = np.random.default_rng(34401)
        poses = []
        for i in range(12):
            q = home if not i else rng.uniform(*bounds)
            p, A = momentum(m, q)
            poses.append(dict(q=q.tolist(), com=p.tolist(), map=A.tolist()))
        records["fixtures"] = poses
    return records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--fixtures", action="store_true")
    args = parser.parse_args()
    config = dict(vehicles={k: record(k, fixtures=args.fixtures) for k in ORDER}, mujoco=mj.__version__)
    args.output.parent.mkdir(exist_ok=True, parents=True)
    args.output.write_text(
        json.dumps(config, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    )


if __name__ == "__main__":
    main()
