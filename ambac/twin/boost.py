"""One-second fixed-posture burns to distinguish alignment from torque balance."""

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..dynamics import motor_effort
from ..simulate import _CALLBACK_LOCK
from . import OUT
from .build import write
from .clearance import audit
from .common import D2R, G0, ISP
from .effort import Vehicle
from .mechanical import fk
from .path import ready
from .strategy import RIGS


def aligned(direction, h=14.0, k=34.0, spread=12.0):
    """Analytic ankle roll and pitch that aim the sole at a given unit vector."""
    q = ready()
    for i in [8, 14]:
        q[i : i + 6] = np.deg2rad([h, spread, 0.0, k, 0.0, 0.0])
    poses = fk(q)
    for side, i, d in [("l", 8, 1), ("r", 14, -1)]:
        x, y, z = poses["shin_" + side][1].T @ direction
        q[i + 4] = d * np.arctan2(-y, z)
        q[i + 5] = np.arctan2(x, np.hypot(y, z))
    return q


def burn(rig, q, u, direction):
    """One second of actual force. This experiment intentionally ends moving."""
    m = rig.m
    d = mj.MjData(m)
    d.qpos[7:] = q
    M = np.empty((m.nv, m.nv))
    count = 250
    m.opt.timestep = 1.0 / count
    peak = 0.0

    def motor(m, d):
        nonlocal peak
        rig.fire(d, u)
        tau = motor_effort(m, d, 400 * (q - d.qpos[7:]) - 40 * d.qvel[6:], M)
        peak = max(peak, float(np.max(abs(tau) / rig.effort)))
        d.ctrl[:] = tau

    with _CALLBACK_LOCK:
        old = mj.get_mjcb_control()
        try:
            mj.set_mjcb_control(motor)
            for _ in range(count):
                mj.mj_step(m, d)
        finally:
            mj.set_mjcb_control(old)
    mj.mj_fwdPosition(m, d)
    mj.mj_fwdVelocity(m, d)
    mj.mj_subtreeVel(m, d)
    v = d.subtree_linvel[1]
    if np.any(d.warning.number) or peak > 1.000001 or abs(d.qpos[7:] - q).max() > 1.0e-6:
        raise AssertionError("Posture hold failed")
    return dict(
        velocity_m_s=v.tolist(),
        along_m_s=float(v @ direction),
        transverse_m_s=float(np.linalg.norm(v - (v @ direction) * direction)),
        angle_deg=float(Rotation.from_quat(d.qpos[3:7], scalar_first=True).magnitude() / D2R),
        rate_deg_s=float(np.linalg.norm(d.qvel[3:6]) / D2R),
        torque_frac=peak,
        kg=float(u.sum() / (ISP * G0)),
    )


def trial(rig, name, q, full=False):
    direction = np.array(rig.ports[0]["axis"])
    x = rig.at(q, accel=direction)
    if full:
        u = rig.caps.copy()
        u[rig.aux] = 0.0
    else:
        u, scale = rig.allocate(x, peak=True)
        u = u / scale
    wrench = x.B @ u
    screen = audit(rig.key, q, u > 0.0)
    if not screen["passed"] or np.any(q < rig.range[0]) or np.any(q > rig.range[1]):
        raise ValueError(f"Layout clearance {name} {screen}")
    loaded = rig.leg & rig.usable
    angles = np.arccos(np.clip(x.n[loaded] @ direction, -1.0, 1.0)) / D2R
    return dict(
        key=rig.key,
        variant=rig.variant,
        name=name,
        mode="all_main_and_legs" if full else "zero_moment",
        q_deg=(q / D2R).tolist(),
        target=direction.tolist(),
        leg_vs_main_deg=angles.tolist(),
        force_kN=(wrench[:3] * 0.001).tolist(),
        moment_kNm=(wrench[3:] * 0.001).tolist(),
        levels_N=u.tolist(),
        main_kN=float(u[rig.main].sum() * 0.001),
        leg_kN=float(u[rig.leg].sum() * 0.001),
        rcs_kN=float(u[rig.aux].sum() * 0.001),
        measured=burn(rig, q, u, direction),
    )


def run():
    records = []
    for key, variant in RIGS:
        rig = Vehicle(key, variant)
        axis = np.array(rig.ports[0]["axis"])
        poses = {"ready": ready()}
        if variant == "kit" or key == "rx78":
            poses["parallel"] = aligned(axis)
            poses["lift"] = aligned(axis, 42.0, 29.0) if key == "rx78" else aligned(axis, 25.0, 30.0)
        for name, q in poses.items():
            for full in (True, False):
                out = trial(rig, name, q, full)
                records.append(out)
                y = out["measured"]
                print(
                    key,
                    variant,
                    name,
                    out["mode"],
                    round(out["moment_kNm"][1], 2),
                    round(y["along_m_s"], 4),
                    round(y["angle_deg"], 4),
                    round(y["kg"], 2),
                )
    write(OUT / "boost.json", records)


if __name__ == "__main__":
    run()
