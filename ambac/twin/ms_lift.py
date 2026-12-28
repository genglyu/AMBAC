"""Liftoff and hover with fixed joints, real registered nozzle lever arms.

The rigid hold is a mechanical lock. Its state is obtained by baking the
specified joint rotations into each local body frame, retaining the full
inertial tree. No constraint links the base to the floor.
"""

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation

from ..experiment import save_csv
from .common import D2R, G0, ISP
from .design_data import DATA
from .ms_authority import Station
from .ms_comparison import ASSETS
from .ms_gravity import BIPEDS, model
from .ms_walk import smooth
from .surface import MOON, LegCurve, pads, sole_geometry, xml

FOLDER = Path("results/film/lift")


def bake(m, source, q):
    tree = ET.fromstring(source)
    for body in tree.iter("body"):
        j = body.find("joint")
        if j is None:
            continue
        i = m.joint(j.get("name")).id
        if np.linalg.norm(m.jnt_pos[i]) > 1.0e-9 or not np.allclose(
            m.body_quat[m.jnt_bodyid[i]], [1, 0, 0, 0]
        ):
            raise ValueError("Unregistered joint transform")
        quat = Rotation.from_rotvec(m.jnt_axis[i] * q[i - 1]).as_quat(scalar_first=True)
        body.set("quat", " ".join(map(str, quat)))
        body.remove(j)
    tree.remove(tree.find("actuator"))
    return ET.tostring(tree, encoding="unicode")


def stance(key):
    _, src = model(key)
    m = mj.MjModel.from_xml_string(src)
    curve = LegCurve(m, measured=True)
    knee = 36 * D2R
    hip = brentq(lambda v: curve.at([0.0, v, knee])[0][0], -0.7, 1.53)
    q = (curve.base + curve.S @ [0.0, hip, knee])[1:]
    return m, q


def actuate(r, m, d, u):
    if not np.array_equal(m.site_bodyid[r.ids], r.bodies):
        raise ValueError("Nozzle registration changed")
    loc = r.points(d)
    force = r.axes(d) * u[:, None]
    d.qfrc_applied.fill(0.0)
    for j in np.flatnonzero(u):
        mj.mj_applyFT(m, d, force[j], r.zeros, loc[j], r.bodies[j], d.qfrc_applied)
    moment = np.cross(loc - d.subtree_com[1], force).sum(axis=0)
    return force.sum(axis=0), moment


def set_at_pose(key, q, axis, *, supply=1.0, sole=True):
    a = Station(ASSETS, key, "swing", posture=q, supply_scale=supply)
    r = a.r
    if not sole:
        # Remove every outlet carried by a foot, including auxiliary valves.
        feet = np.array([r.m.body("foot_" + side).id for side in "lr"])
        a.flags &= ~np.isin(r.bodies, feet)
        a.enabled = a.gate()
        r.steering_axes = a.drive.initial.copy()
        a.fan(r.at(q))
    max_acc, u, tau, axes, points, mask = a.sample(axis)
    # A second LP removes opposing pairs that would waste propellant.
    x = r.at(q, accel=axis * max_acc)
    u, _ = r.allocate(x, permitted=mask)
    return a, max_acc, u


def hover(key, g, supply, sole, dt, out):
    m0, q = stance(key)
    name, src = model(key)
    a, acc, u = set_at_pose(key, q, np.array([0.0, 0.0, 1.0]), supply=supply, sole=sole)
    r = a.r
    source = bake(m0, src, q)
    m = mj.MjModel.from_xml_string(xml(g, dt=dt, source=source))
    assert m.nv == 6 and m.nu == 0 and not m.neq
    d = mj.MjData(m)
    feet = np.array([m.body("foot_" + k).id for k in "lr"])
    soles, half, _ = sole_geometry(m)
    mj.mj_fwdPosition(m, d)
    np.testing.assert_allclose(d.xpos, r.d.xpos, atol=1e-6)
    np.testing.assert_allclose(d.site_xpos, r.d.site_xpos, atol=1e-6)
    d.qpos[2] -= pads(d, feet, soles)[:, 2].min()
    mj.mj_fwdPosition(m, d)
    start = d.subtree_com[1].copy()
    t = np.arange(round(10.0 / dt) + 1) * dt
    z = {
        k: np.zeros((len(t), n))
        for k, n in dict(
            qpos=27, qvel=26, com=3, velocity=3, u=r.ng, normal=2, lowest=2, force=3, moment=3
        ).items()
    }
    z.update(t=t, names=np.array(r.names), axes=r.steering_axes.copy(), ids=r.steering.ids)
    tmp = np.zeros(6)
    for i, time in enumerate(t):
        mj.mj_step1(m, d)
        mj.mj_subtreeVel(m, d)
        v = d.subtree_linvel[1]
        diff = d.subtree_com[1] - start
        ratio = smooth((time - 0.55) / 0.14) * np.clip(
            (g + 3.6 * (1.0 - diff[2]) - 3.7 * v[2]) / max(1.0e-9, acc), 0, 1
        )
        z["u"][i] = act = ratio * u
        z["force"][i], z["moment"][i] = actuate(r, m, d, act)
        z["qpos"][i, :7] = d.qpos
        z["qpos"][i, 7:] = q
        z["qvel"][i, :6] = d.qvel
        z["com"][i] = d.subtree_com[1]
        z["velocity"][i] = v
        z["lowest"][i] = pads(d, feet, soles)[:, 2] - np.abs(d.xmat[feet, 6:8]) @ half
        mj.mj_step2(m, d)
        for j, con in enumerate(d.contact):
            ident = m.geom_bodyid[con.geom[1]]
            if ident not in feet:
                raise ArithmeticError("Non-foot ground contact")
            mj.mj_contactForce(m, d, j, tmp)
            z["normal"][i, int(ident == feet[1])] += tmp[0]
    if d.warning.number.any():
        raise ArithmeticError("Integrator warning")
    w = t >= 9.0
    rise = z["com"][:, 2] - start[2]
    phi = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True).magnitude() / D2R
    clear = z["lowest"].min(1)
    peak = clear.max()
    off = peak > 0.05
    held = bool(
        off
        and abs(rise[w] - 1).max() < 0.01
        and abs(z["velocity"][w, 2]).max() < 0.01
        and np.max(phi[w]) < 0.1
        and not z["normal"][w].any()
    )
    budget = DATA[key]["thrust_kgf"] * G0 * supply
    ident = f"{key}_{'earth' if g == G0 else 'moon'}_{'vent' if sole else 'closed'}_{supply:g}"
    row = dict(
        id=ident,
        vehicle=key,
        gravity=g,
        supply_x=supply,
        allow_sole=sole,
        step_s=dt,
        mass_kg=r.mass,
        thrust_N=budget,
        ideal_ratio=budget / r.mass / g,
        trim_m_s2=acc,
        trim_ratio=acc / g,
        weight_limit_kg=acc * r.mass / g,
        boost_min=supply * g / acc,
        peak_clearance_m=peak,
        lift=bool(off),
        hover=held,
        first_clear_s=float(t[clear > 0.05][0]) if off else None,
        final_vertical_error_m=abs(rise[w] - 1).max(),
        max_horizontal_m=np.linalg.norm(z["com"][:, :2] - start[:2], axis=1).max(),
        tilt_deg=phi.max(),
        max_jet_moment_Nm=np.linalg.norm(z["moment"], axis=1).max(),
        fuel_kg=z["u"][:-1].sum() * dt / (ISP * G0),
        main_N=u[r.main].sum(),
        foot_N=u[r.leg].sum(),
        rcs_N=u[r.aux].sum(),
    )
    if out is not None and dt == 0.001:
        np.savez_compressed(out / (ident + ".npz"), **z)
    print(
        key,
        g,
        supply,
        sole,
        dt,
        round(acc, 4),
        round(peak, 4),
        off,
        held,
        round(row["tilt_deg"], 6),
        flush=True,
    )
    return row


def run(job):
    return hover(*job)


def main():
    from concurrent.futures import ProcessPoolExecutor

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, default=FOLDER)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(6) as pool:
        rows = list(
            pool.map(
                run,
                [
                    (k, g, x, f, dt, a.out)
                    for k in BIPEDS
                    for dt in (0.001, 0.0005)
                    for g, x, f in [
                        (MOON, 1.0, True),
                        (MOON, 1.0, False),
                        (G0, 1.0, True),
                        (G0, 1.0, False),
                        (G0, 6.0, True),
                    ]
                ],
            )
        )
    save_csv(a.out / "fixed.csv", rows)
    (a.out / "fixed.json").write_text(json.dumps(rows, allow_nan=False, indent=2) + "\n")


if __name__ == "__main__":
    main()
