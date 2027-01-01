"""Kinematics, inertial frames and numerical fixtures for the installed URDFs."""

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.installed import visual_binding
from ambac.twin.ms_inputs import UNPACKED as MODELS

LABELS = dict(rx78="高达", zaku="扎古", ball="铁球", zeong="吉翁号", oggo="食人魔机动舱")


def momentum(model, q):
    d = mj.MjData(model)
    d.qpos[7:] = q
    mj.mj_fwdPosition(model, d)
    matrix = np.zeros((3, model.nv))
    mj.mj_angmomMat(model, d, matrix, 1)
    return d.subtree_com[1].copy(), matrix[:, 3:]


def mechanical_tree(key, a, ports, *, fixtures=False):
    r = a.original
    m = r.m
    visual, _ = visual_binding(key, MODELS)
    if [j["name"] for j in visual["joints"]] != [
        m.joint(j).name for j in range(1, m.njnt)
    ] or not np.allclose(visual["pose"], a.start[: a.n]):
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
        for j in [2, 6, 10, 16]:
            bounds[:, j] = np.deg2rad([-12, 12])
        for j in (12, 13, 18, 19):
            bounds[:, j] = r.range[:, j]
    else:
        bounds[0, [1, 4]] = np.maximum(bounds[0, [1, 4]], np.deg2rad(-2))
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
        supply=float(r.data["budgets"]["total_N"]),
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
