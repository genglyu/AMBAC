"""Reproduce the two forward resolutions and split the verified 30-degree rotation three ways."""

import argparse
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.steering import right_jacobian
from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.gate import digest, series_digest
from ambac.twin.design_data import ORDER
from scripts.conference import fuel
from scripts.conference.media import OUT, pack
from scripts.documentary.pack import arr, clip


def progress(a, z, index=8):
    """Use the world-frame angular momentum matrix including all three moving rotors."""
    model = a.rig.m
    t = z["t"]
    x = z["qpos"]
    v = z["qvel"]
    d = mj.MjData(model)
    mat = np.empty((len(t), 3, model.nv))
    for q, b in zip(x, mat, strict=True):
        d.qpos[:] = q
        mj.mj_kinematics(model, d)
        mj.mj_comPos(model, d)
        mj.mj_angmomMat(model, d, b, 1)
    L = mat[:, :, 3:6]
    rot = Rotation.from_quat(x[:, 3:7], scalar_first=True)
    if (
        abs(mat[:, :, :3]).max() > 1e-7
        or abs((mat @ v[:, :, None])[:, :, 0] - z["H"]).max() > 1e-6
        or abs(rot.inv().as_matrix() @ mat[:, :, -3:] - a.inertia * np.eye(3)).max() > 1e-5
    ):
        raise ValueError("Inconsistent angular momentum")
    limbs = (mat[:, :, 6:-3] @ v[:, 6:-3, None])[:, :, 0]
    wheels = (mat[:, :, -3:] @ v[:, -3:, None])[:, :, 0]
    omega = np.linalg.solve(L, np.stack([-limbs, -wheels, z["H"]], axis=2))
    r = (rot[0].inv() * rot).as_rotvec()
    if abs(omega.sum(axis=2) - v[:, 3:6]).max() > 1e-7 or np.linalg.norm(r, axis=1).max() > 3.13:
        raise ValueError("Wrong rate or log branch")
    dr = np.linalg.solve(right_jacobian(r), omega)
    steps = 0.5 * (dr[1:] + dr[:-1]) * np.diff(t)[:, None, None]
    total = np.rad2deg(np.cumsum(steps, axis=0))
    n = DIRECTIONS[index]
    axial = np.vstack((np.zeros(3), np.einsum("j,kjl->kl", n, total)))
    error = float(np.linalg.norm(total.sum(axis=2) - np.rad2deg(r[1:]), axis=1).max())
    if error > 0.0001 or abs(axial[-1].sum() - 30) > 0.0011:
        raise ValueError(f"Unclosed decomposed motion {error}")
    return axial, error


def motion(a, role, trial):
    z = fuel.check_program(a, role == "locked", trial, replay=True)
    axial, err = progress(a, z)
    last = trial["readings"][-1]
    idx = np.arange(0, len(z["t"]), 48)
    if not np.allclose(z["t"][idx], np.arange(1001) / 50, atol=1e-10, rtol=0):
        raise ValueError("Frame loss")
    if (
        abs(z["integrals"][-1, -1] - last["scalar_Ns"]) > 1e-5
        or abs(z["integrals"][-1, 7] / 1000 - last["work_kJ"]) > 1e-5
    ):
        raise ValueError("Accounting changed")
    meta = dict(
        id=role, time=18, vehicle=a.name, command=digest(trial["commands"]), trace=series_digest(z)
    )
    sample = clip(z | dict(qpos=z["qpos"][:, :-3]), meta, index=idx)
    sample.update(
        progress_deg=arr(axial[idx]),
        closure_deg=err,
        relative_Nms=arr(z["qvel"][idx, -3:] * a.inertia),
        capacity_Nms=a.settings()["capacity_Nms"],
        power_kW=arr(np.maximum(z["tau"][idx] * z["qvel"][idx, 6:], 0).sum(1) / 1000, 5),
        wheel_pct=arr(z["qvel"][idx, -3:] / a.rig.speed[-3:] * 100, 4),
        impulse_Ns=arr(z["integrals"][idx, -1], 5),
        work_kJ=arr(z["integrals"][idx, 7] / 1000, 5),
    )
    if not z["u"].any():
        del sample["u"]
    print(a.name, role, axial[-1].round(5), err, flush=True)
    return sample


def save(key, folder=None):
    slot = key, 8, "rated"
    runs = fuel.phases(folder, slot) if folder else fuel.documents()[fuel.label(*slot)]
    a = fuel.checked(slot, runs)
    shots = {name: motion(a, name, trial) for name, trial in fuel.selected(slot, runs)}
    if set(shots) != {"active", "locked"}:
        raise ValueError("Need both arms of the paired example")
    pack(OUT / f"replay/fuel-{key}.json", shots)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("key", choices=ORDER)
    parser.add_argument("--folder", type=Path)
    args = parser.parse_args()
    save(args.key, args.folder)
