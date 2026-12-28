"""Compact, measured state channels shared by the portable and local viewers."""

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as R

from .dynamics import G0, ISP
from .origin import Layout, dexterous


def rows(m, t, qpos, qvel, *, integral=None, power=None, plate=None, gap=None, forces=None, count=260):
    """Time, qpos, body omega, COM speed, positive work, fuel, power, H, COM, gap,
    plate XYZ and quaternion, then the optional twelve world thrust components.
    """
    d = mj.MjData(m)
    geom = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, "shield")
    idx = np.unique(np.rint(np.linspace(0, len(t) - 1, min(len(t), count + 1))).astype(int))
    firing = forces is not None and np.max(np.abs(forces)) > 1e-9
    values = np.zeros((len(idx), 59 if m.nu == 20 else 55 if firing else 43))
    values[:, 0] = t[idx]
    if m.nu == 20:
        from .soles import ANKLE_IDS, LIFT16

        values[:, 1:8] = qpos[idx, :7]
        values[:, 8:24] = qpos[idx][:, 7 + np.array(LIFT16)]
        values[:, 55:] = qpos[idx][:, 7 + np.array(ANKLE_IDS)]
    else:
        values[:, 1:24] = qpos[idx]
    values[:, 24:27] = np.rad2deg(qvel[idx, 3:6])
    if integral is not None:
        values[:, 28] = integral[idx, 9] / 1000.0
        values[:, 29] = integral[idx, 6] / (G0 * ISP)
    if power is not None:
        values[:, 30] = power[idx] / 1000.0
    if gap is not None:
        values[:, 35] = gap[idx]
    if plate is not None:
        values[:, 36:43] = plate[idx]
    if firing:
        values[:, 43:55] = forces[idx]
    for j, i in enumerate(idx):
        d.qpos[:] = qpos[i]
        d.qvel[:] = qvel[i]
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_subtreeVel(m, d)
        values[j, 27] = np.linalg.norm(d.subtree_linvel[1])
        values[j, 31] = np.linalg.norm(d.subtree_angmom[1]) / 1000
        values[j, 32:35] = d.subtree_com[1]
        if plate is None and geom >= 0:
            values[j, 36:39] = d.geom_xpos[geom]
            values[j, 39:43] = R.from_matrix(d.geom_xmat[geom].reshape(3, 3)).as_quat(scalar_first=True)
    if not np.isfinite(values).all():
        raise ValueError("Invalid replay samples")
    return np.round(values, 6).tolist()


def accumulate(frames, chunk):
    """Join consecutive phases, accounting for local clock and work integrals."""
    if not frames:
        return chunk
    first, last = chunk[0], frames[-1]
    if np.linalg.norm(np.asarray(first[1:24]) - last[1:24]) > 1e-5:
        raise ValueError("State discontinuity in replay")
    for row in chunk:
        for j in (0, 28, 29):
            row[j] = round(row[j] + last[j], 6)
    return frames[:-1] + chunk


def motion(data, m=None, count=260, coast=True):
    m = dexterous() if m is None else m
    frames = rows(
        m,
        data["t"],
        data["qpos"],
        data["qvel"],
        integral=data["integral"],
        power=data["power"],
        forces=data["jet_force"],
        count=count,
    )
    if coast:
        hold = data["hold"]
        more = rows(m, hold[:, 0], hold[:, 1 : m.nq + 1], hold[:, m.nq + 1 :])
        frames = accumulate(frames, more)
    return frames


def playback(rec, data, count=260):
    return dict(
        stats=rec["stats"],
        frames=motion(data, dexterous(Layout(**rec["layout"])), count),
        layout=rec["layout"],
        goal=rec["plan"]["goal"],
    )


def serial(value):
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(str(type(value)))
