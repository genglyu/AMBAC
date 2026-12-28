"""One-handed load test under Earth gravity.

Only the weight and translational inertia of the payload are represented.
An ideal load point at the registered left-hand grip transmits no applied
couple. No Zaku geometry, grasp constraint, bracing or thrusters are used.
"""

import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .common import D2R, G0
from .condition import assemble
from .design_data import DATA
from .ms_gravity import model
from .ms_walk import forward
from .slew import step
from .surface import LegCurve, pads, pose, xml

RACK = Path("results/twin/profiles/ms/gear/rx78/rack.json")
WEIGHT = DATA["zaku"]["gross_kg"]
OUT = Path("results/film/hoist")


def setup(payload=WEIGHT, dt=0.0005):
    key, source = model("rx78")
    craft = assemble(key)
    u = mj.MjModel.from_xml_string(source)
    c = LegCurve(u, measured=True)
    q = c.evaluate(c.height(44.0))[0][1:]
    tree = ET.fromstring(xml(G0, dt=dt, source=source))
    palm = json.loads(RACK.read_text())["palm_m"]
    body = ET.SubElement(
        tree.find(".//body[@name='fore_l']"), "body", name="payload", pos=" ".join(map(str, palm))
    )
    # Infinitesimal nonzero inertia keeps the MuJoCo body well-defined.
    ET.SubElement(body, "inertial", pos="0 0 0", mass=str(payload), diaginertia=".001 .001 .001")
    m = mj.MjModel.from_xml_string(ET.tostring(tree, encoding="unicode"))
    d = mj.MjData(m)
    pose(d, m, 0.0, q, c.soles[0])
    feet = [m.body("foot_" + k).id for k in "lr"]
    mj.mj_fwdPosition(m, d)
    origin = pads(d, feet, c.soles).mean(0)
    d.qpos[:3] -= origin
    return craft, c, m, d, feet


def wrench(m, d, c, feet, acc, *, balance=True):
    mat = np.empty((m.nv, m.nv))
    mj.mj_fwdPosition(m, d)
    mj.mj_fwdVelocity(m, d)
    mj.mj_fullM(m, d, mat)
    rhs = d.qfrc_bias + mat @ acc
    F = rhs[:3]
    W = rhs[3:6] + np.cross(d.qpos[:3], F)
    p = np.array([-W[1], W[0]]) / F[2]
    extent = c.pad + [0.0, c.spacing]
    margin = np.min(extent - abs(p))
    share = np.clip(0.5 * (p[1] / c.spacing + 1.0), 0.08, 0.92)
    dy = p[1] - (2.0 * share - 1.0) * c.spacing
    points = np.array([[p[0], c.spacing + dy, 0.0], [p[0], -c.spacing + dy, 0.0]])
    forces = np.outer([share, 1.0 - share], F)
    forces[:, 0] += (
        np.array([-1.0, 1.0]) * (W[2] - np.cross(points, forces)[:, 2].sum()) / (2 * c.spacing)
    )
    if balance and (
        F[2] <= 0
        or margin < 0.0
        or abs(dy) >= c.pad[1]
        or np.any(np.linalg.norm(forces[:, :2], axis=1) > 0.7 * forces[:, 2])
    ):
        raise ValueError(f"Support infeasible at {p}")
    out = np.zeros(m.nv)
    for f, x, b in zip(forces, points, feet, strict=True):
        mj.mj_applyFT(m, d, f, np.zeros(3), x, b, out)
    if max(abs(out[:6] - rhs[:6])) > 1.0e-5:
        raise ArithmeticError("Support wrench")
    return rhs[6:] - out[6:], p, margin


def steady():
    craft, c, m, d, feet = setup()
    arm = m.body("payload").id
    results = []
    for name, angles in dict(
        low=[-20, 10, 0, 58],
        curl=[-20, 10, 0, 110],
        forward=[10, 10, 0, 85],
        reach=[90, 0, 0, 0],
        above=[125, 5, 0, 75],
    ).items():
        d.qpos[7:11] = np.deg2rad(angles)
        tau, p, margin = wrench(m, d, c, feet, np.zeros(m.nv), balance=False)
        v = d.xpos[arm] - d.xpos[m.body("upper_l").id]
        axle = np.array([0, 1, 2, 3])
        moment = np.cross(d.xpos[arm] - d.xanchor[1:5], np.array([0.0, 0.0, -WEIGHT * G0]))
        extra = -np.sum(moment * d.xaxis[1:5], axis=1)
        bounds = m.actuator_ctrlrange[axle, 1]
        results.append(
            dict(
                pose=name,
                payload_kg=WEIGHT,
                lever_m=float(np.linalg.norm(v[:2])),
                pressure_x_m=p[0],
                pressure_y_m=p[1],
                support_margin_m=margin,
                gravity_N=WEIGHT * G0,
                hand_height_m=d.xpos[arm, 2],
                payload_shoulder_MNm=extra[0] * 1.0e-6,
                shoulder_MNm=tau[0] * 1.0e-6,
                elbow_MNm=tau[3] * 1.0e-6,
                max_arm_ratio=max(abs(tau[axle]) / bounds),
                in_support=bool(margin > 0),
                angles_deg=angles,
            )
        )
    return results


def template(m, d, c, feet, duration, low=58.0, high=110.0):
    t = np.linspace(0.0, duration + 2.0, round((duration + 2.0) * 150) + 1)
    u = np.clip((t - 0.45) / duration, 0.0, 1.0)
    law = np.column_stack(step(u)) * D2R * (high - low) / np.array([1.0, duration, duration**2])
    law[:, 0] += low * D2R
    tau = np.zeros((len(t), 20))
    xy = np.zeros((len(t), 2))
    hand = np.zeros((len(t), 3))
    q = np.zeros((len(t), m.nq))
    dq = np.zeros((len(t), m.nv))
    arm = m.body("payload").id
    d.qpos[7:10] = np.deg2rad([-20.0, 10.0, 0.0])
    acc = np.zeros(m.nv)
    for i, (a, b, h) in enumerate(law):
        d.qpos[10] = a
        d.qvel[9] = b
        acc[9] = h
        q[i] = d.qpos
        dq[i] = d.qvel
        tau[i], xy[i], _ = wrench(m, d, c, feet, acc)
        hand[i] = d.xpos[arm]
    return dict(t=t, q=q, dq=dq, tau=tau, xy=xy, hand=hand)


def dynamic(job):
    from .common import fk

    duration, dt, scale, out = job
    craft, c, m, d, feet = setup(dt=dt)
    bounds = m.actuator_ctrlrange[:, 1].copy()
    m.actuator_ctrlrange[:] *= scale
    ref = template(m, d, c, feet, duration)
    t = np.arange(round((duration + 2.0) / dt) + 1) * dt
    z = forward(m, ref, t, servo=18.0)
    location = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
    joints = z["qpos"][:, 7:]
    h, R = fk(craft.plant.joints, joints)["fore_l"]
    hand = z["qpos"][:, :3] + location.apply(h + R @ m.body("payload").pos)
    base = craft.vehicle("native")
    body = craft.audit(joints, False)
    peak = abs(z["request"]).max(0)
    f = z["force"].sum(1)
    impulse = (f - [0.0, 0.0, m.body_mass.sum() * G0])[:-1].cumsum(0) * dt
    vel = z["velocity"]
    err = np.linalg.norm(impulse - m.body_mass.sum() * (vel[1:] - vel[0]), axis=1)
    t0 = t >= 0.3
    speed = np.linalg.norm(vel[t > t[-1] - 0.5], axis=1).max()
    work = z["tau"][:-1] * np.diff(joints, axis=0)
    tg = np.linalg.norm(z["feet"] - z["feet"][0], axis=-1).max()
    phi = location.magnitude().max() / D2R
    margin = np.min(c.pad + [0.0, c.spacing] - abs(z["cop"][t0, :2]))
    error = np.linalg.norm(hand[-1] - ref["hand"][-1])
    util = peak / bounds
    row = dict(
        duration_s=duration,
        dt_s=dt,
        payload_kg=WEIGHT,
        scale=scale,
        rise_m=hand[-1, 2] - hand[0, 2],
        hand_endpoint_error_m=error,
        tilt_deg=phi,
        shoulder_MNm=peak[0] * 1.0e-6,
        elbow_MNm=peak[3] * 1.0e-6,
        ankle_MNm=peak[13] * 1.0e-6,
        reference_ratio=max(util),
        load=max(util) / scale,
        limiter=m.joint(int(util.argmax()) + 1).name,
        pressure_margin_m=margin,
        rate=np.max(abs(z["qvel"][:, 6:]) / base.speed),
        support_min_kN=z["force"][t0, :, 2].min() * 0.001,
        payload_gravity_MJ=WEIGHT * G0 * (hand[-1, 2] - hand[0, 2]) * 1.0e-6,
        positive_work_MJ=np.maximum(work, 0.0).sum() * 1.0e-6,
        foot_drift_m=tg,
        linear_error_Ns=err.max(),
        hold_speed_m_s=speed,
        body=body["passed"],
    )
    row.update(
        passed=bool(
            body["passed"]
            and max(util) < scale
            and row["rate"] < 1.0
            and phi < 0.3
            and tg < 0.02
            and speed < 0.01
            and margin > 0
            and error < 0.02
            and row["support_min_kN"] > 0.0
        )
    )
    if out and dt == 0.0005:
        np.savez_compressed(
            out / f"lift_{duration:g}.npz",
            hand=hand,
            **{k: z[k] for k in ("t", "qpos", "qvel", "com", "velocity", "tau", "force", "cop")},
        )
    return row


def main():
    from concurrent.futures import ProcessPoolExecutor

    from ..experiment import save_csv

    OUT.mkdir(parents=True, exist_ok=True)
    data = steady()
    save_csv(OUT / "static.csv", data)
    with ProcessPoolExecutor(6) as tasks:
        ds = list(
            tasks.map(dynamic, [(t, dt, 10.0, OUT) for t in (3.0, 4.0, 6.0) for dt in (0.0005, 0.00025)])
        )
    save_csv(OUT / "lift.csv", ds)
    for r in ds:
        print(r["duration_s"], r["dt_s"], r["passed"], r["reference_ratio"], r["hand_endpoint_error_m"])


if __name__ == "__main__":
    main()
