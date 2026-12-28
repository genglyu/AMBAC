"""Payload error at main ignition.

Hold the actual joints at the requested posture, remove all attitude jets
and integrate a one-second burn from rest. A retained plate is rigid. In the
detached condition the plate is already clear. This isolates trim sensitivity
from differences in the prior turn. No rotation is prescribed or cancelled.
"""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..simulate import _CALLBACK_LOCK
from .common import D2R, fk
from .flight import Motor, norm
from .ms_armed_mesh import Survey
from .ms_inputs import UNPACKED
from .ms_rush import OUT, geometry
from .ms_rush_plan import rig, solve_trim, transition
from .payload import conserved, update
from .state_study import write_rows


def initial(pair, r, drive, trim, source, retain):
    """Audit all ports at this one fixed shape, then use the clear subset."""
    q = np.deg2rad(trim["q_deg"])
    axes = np.array([trim["axes"][k] for k in drive.names])
    r.steering_axes = axes
    if not drive.clear(drive.coordinates(axes)).all():
        raise ValueError("Blocked main valve")
    pc = pair[0].plant.parts["fore_l"][-1]
    x, R = fk(pair[0].plant.joints, q)["fore_l"]
    centre = x + R @ pc["center"] if retain else np.array([0.0, 0.0, 200.0])
    z = dict(
        qpos=np.tile(np.r_[np.zeros(3), 1.0, np.zeros(3), q], (2, 1)),
        shield=np.tile(np.r_[centre, Rotation.from_matrix(R).as_quat(scalar_first=True)], (2, 1)),
        lit=np.ones(2, bool),
        u=np.array([r.caps, np.zeros(r.ng)]),
        t=np.array([0.0, 0.04]),
        gimbal=np.broadcast_to(axes, (2, 2, 3)),
    )
    z["lip"] = drive.sites(z["gimbal"])
    survey = Survey(source, "rifle", pair[0], pair[0].vehicle("native"))
    result = geometry(pair, drive, z, {}, survey)
    proxy, surface = result["proxy"], result["surface"]
    if proxy["body"] or surface["contacts"]:
        raise ArithmeticError("Unreachable loaded posture")
    exclude = {x.split("/")[0] for x in proxy["plume"]}
    exclude.update(x.split("/")[1] for x in surface["exhaust"]["hits"])
    allowed = r.usable & ~np.isin(r.names, list(exclude))
    if not allowed[~r.aux].all():
        raise ArithmeticError(f"Steady plume not clear: {exclude}")
    levels = np.zeros(r.ng)
    levels[[r.names.index(n) for n in trim["ports"]]] = trim["thrust_N"]
    return q, axes, levels, allowed


def capacity(r, q, trim, allowed):
    """Fixed posture and bell angles, zero moment, with clear RCS available."""
    out = {}
    for name, n in [("chest", [1.0, 0.0, 0.0]), ("dash", trim["direction"])]:
        for group, mask in [
            ("all", allowed),
            ("no_sole", allowed & ~r.leg),
            ("boost_only", allowed & ~r.aux),
        ]:
            _, amp = r.capacity(r.at(q, accel=n), permitted=mask)
            out[f"{name}_{group}_m_s2"] = float(amp)
    return out


def burst(r, q, axes, levels, dt):
    m = r.m
    m.opt.timestep = dt
    s = mj.MjData(m)
    s.qpos[7:] = q
    update(m, s)
    s.qpos[:3] -= s.subtree_com[1]
    n = round(1.0 / dt)
    motor = Motor(r, transition(q, q, 1.0, np.arange(2 * n + 1) * dt * 0.5), dt)
    motor.steering = np.broadcast_to(axes, (2 * n + 1, 2, 3))
    motor.levels = levels
    motor.moment_origin = np.zeros(3)
    data = []
    with _CALLBACK_LOCK:
        previous = mj.get_mjcb_control()
        try:
            for i in range(n + 1):
                update(m, s)
                if s.nefc or s.warning.number.any():
                    raise ArithmeticError("Contact or warning during burn")
                if i in (0, n // 5, n // 2, n):
                    angle = Rotation.from_quat(s.qpos[3:7], scalar_first=True).magnitude() / D2R
                    diff = conserved(m, s) - np.r_[motor.total[:6], motor.total[6] + motor.total[8]]
                    data.append((angle, norm(s.qvel[3:6]) / D2R, norm(diff)))
                if i == n:
                    break
                motor.step, motor.sub = i, 0
                mj.set_mjcb_control(motor)
                mj.mj_step(m, s)
                mj.set_mjcb_control(None)
                if motor.sub != 4:
                    raise ArithmeticError("Expected four RK stages")
        finally:
            mj.set_mjcb_control(previous)
    if motor.effort_frac > 1 or motor.range_excess or max(v[2] for v in data) > 1.0e-3:
        raise ArithmeticError("Failed burn verification")
    return dict(
        angle_200ms_deg=data[1][0],
        angle_500ms_deg=data[2][0],
        angle_1s_deg=data[3][0],
        rate_1s_deg_s=data[3][1],
        torque_ratio=motor.effort_frac,
        tracking_deg=float(np.max(abs(s.qpos[7:] - q)) / D2R),
    )


def evaluate(root=OUT, source=UNPACKED):
    cases = []
    with TemporaryDirectory() as tmp:
        trims = {}
        for keep in (False, True):
            pair, plants, drive = rig(Path(tmp), retain=keep)
            trims[keep] = solve_trim(pair[0 if keep else 1], plants[1], drive)
        for actual in (False, True):
            pair, plants, drive = rig(Path(tmp), retain=actual)
            r = plants[1]
            for planned, trim in trims.items():
                q, axes, u, openings = initial(pair, r, drive, trim, source, actual)
                st = r.at(q)
                wrench = st.B @ u
                label = dict(
                    attached=actual,
                    trim_attached=planned,
                    mass_kg=r.mass,
                    moment_Nm=float(norm(wrench[3:])),
                    force_N=float(norm(wrench[:3])),
                    initial_accel_m_s2=float(norm(wrench[:3]) / r.mass),
                )
                c = capacity(r, q, trim, openings)
                for dt in (0.002, 0.001):
                    row = burst(r, q, axes, u, dt)
                    if (row["angle_1s_deg"] < 0.0001) != (actual == planned):
                        raise ArithmeticError("Unexpected payload counterfactual")
                    cases.append(dict(label, step_s=dt, **c, **row))
                    print(
                        actual, planned, dt, round(label["moment_Nm"], 2), round(row["angle_1s_deg"], 6)
                    )
    root.mkdir(exist_ok=True, parents=True)
    write_rows("response", cases, root)
    return cases


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=OUT)
    p.add_argument("--archive", type=Path, default=UNPACKED)
    opt = p.parse_args()
    evaluate(opt.output, opt.archive)
