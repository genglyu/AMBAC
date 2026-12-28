"""Delayed ankle feedback, pressure authority and rigid forward tipping.

The geometric scale control has constant density, geometrically similar
ground compliance and dynamically similar motors. The smaller reference
is not meant to represent a measured human or a particular robot.
"""

from dataclasses import dataclass
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import root

from .common import D2R, G0
from .condition import assemble
from .flight import norm
from .ms_gravity import model
from .ms_walk import Gait, Hardware, ik, leg_dims
from .surface import MOON, sole_geometry, xml


def scale_plant(src, ratio):
    if ratio == 1:
        return src
    tree = ET.fromstring(src)

    def mul(node, key, r):
        if key in node.attrib:
            node.set(key, " ".join(f"{r * float(x):.15g}" for x in node.get(key).split()))

    for part in tree.iter():
        mul(part, "pos", ratio)
        mul(part, "size", ratio)
        mul(part, "mass", ratio**3)
        mul(part, "fullinertia", ratio**5)
        mul(part, "ctrlrange", ratio**4)
        if "solimp" in part.attrib:
            a = part.get("solimp").split()
            a[2] = str(float(a[2]) * ratio)
            part.set("solimp", " ".join(a))
    return ET.tostring(tree, encoding="unicode")


@dataclass(frozen=True)
class Challenge:
    key: str = "rx78"
    gravity: float = G0
    scale: float = 1.0
    delta: float = 0.065
    hardware: Hardware = Hardware()
    gain: float = 2.0
    servo: float = 2.0
    dt: float = 0.001


def start(s):
    k, p = model(s.key)
    m = mj.MjModel.from_xml_string(xml(s.gravity, source=p))
    L = s.scale
    msmall = scale_plant(xml(s.gravity, dt=s.dt * np.sqrt(L), source=p, contact_rate=1 / np.sqrt(L)), L)
    sole, size, _ = sole_geometry(m)
    h, L1, L2 = leg_dims(m)
    stance = Gait(gap=0.22, depth=0.35, push_x=0.45)
    ankle = np.zeros((1, 2, 4))
    ankle[:, :, 1] = [h + stance.gap, -h - stance.gap]
    ankle[:, :, 2] = -sole[:, 2]
    d = mj.MjData(m)
    zero = np.zeros(1)

    def posture(xy):
        base = np.r_[xy, L1 + L2 - stance.depth - sole[0, 2]][None, :]
        q = ik(m, stance, ankle, base, zero, zero)
        d.qpos[:] = q[0]
        mj.mj_fwdPosition(m, d)
        return d.subtree_com[1, :2] - [stance.push_x, 0.0]

    sol = root(posture, [stance.push_x, 0.0])
    if norm(posture(sol.x)) > 1.0e-8:
        raise ArithmeticError("Static balance failed")
    pos = d.qpos.copy()
    pos[:3] *= L
    m = mj.MjModel.from_xml_string(msmall)
    m.actuator_ctrlrange[:] *= s.hardware.torque
    d = mj.MjData(m)
    d.qpos[:] = pos
    mj.mj_fwdPosition(m, d)
    mj.mj_fwdVelocity(m, d)
    com = d.subtree_com[1].copy()
    mg = m.body_mass.sum() * s.gravity
    moment = np.zeros(m.nv)
    for side in "lr":
        b = m.body("foot_" + side).id
        mj.mj_applyFT(
            m,
            d,
            np.array([0.0, 0.0, mg / 2]),
            np.zeros(3),
            np.array([com[0], (1 if side == "l" else -1) * (h + stance.gap) * L + com[1], 0.0]),
            b,
            moment,
        )
    req = d.qfrc_bias - moment
    assert norm(req[:6]) < 1.0e-5
    caps = m.actuator_ctrlrange[:, 1]
    if max(abs(req[6:]) / caps) > 1:
        raise ArithmeticError("Insufficient static torque")
    return (
        m,
        pos,
        com,
        req[6:].copy(),
        (sole[0, 0] + size[0]) * L - com[0],
        (size[0] - sole[0, 0]) * L + com[0],
    )


def tipping(s, plant):
    m, q, c, tau, front, back = plant
    d = mj.MjData(m)
    d.qpos[:] = q
    mj.mj_fwdPosition(m, d)
    M = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, M)
    pivot = c + [front, 0, -c[2]]
    direction = np.array([0.0, 1.0, 0.0])
    # Angular velocity is one rad/s about a lateral, fixed toe hinge.
    v = np.r_[np.cross(direction, q[:3] - pivot), direction, np.zeros(m.nu)]
    inertia = v @ M @ v
    k = m.body_mass.sum() * s.gravity * norm(pivot - c) / inertia

    def end(t, p):
        return p[0] - 35 * D2R

    end.terminal = True
    sol = solve_ivp(
        lambda t, y: [y[1], k * np.sin(y[0])],
        [0, 60],
        [2 * D2R, 0],
        events=end,
        rtol=1.0e-10,
        atol=1.0e-12,
    )
    return dict(
        height=c[2],
        tip_s=sol.t_events[0][0],
        T=np.sqrt(c[2] / s.gravity),
        critical_tilt_deg=np.arctan2(front, c[2]) / D2R,
        inertia=inertia,
    )


def play(s, plant, delay, *, extra=10.0, store=False):
    m, q, c, tau, front, back = plant
    dt = m.opt.timestep
    d = mj.MjData(m)
    d.qpos[:] = q
    L = s.scale
    mg = m.body_mass.sum() * s.gravity
    T = np.sqrt(c[2] / s.gravity)
    dv = s.delta * np.sqrt(c[2] * s.gravity)
    start = round(0.55 * T / dt)
    count = round(0.1 * T / dt)
    respond = start + round(delay / dt)
    n = start + round(extra * T / dt)
    ankle = np.array([13, 19])
    g = s.gravity / G0
    a = (
        np.array([2.0, 2.0, 0.9, 1.2] * 2 + [12.0, 14.0, 3.8, 8.0, 5.0, 8.0] * 2)
        * 1.0e6
        * s.servo
        * L**4
        * g
    )
    b = (
        np.array([0.24, 0.24, 0.064, 0.098] * 2 + [1.1, 1.1, 0.27, 0.62, 0.14, 0.29] * 2)
        * 1.0e6
        * np.sqrt(s.servo * g)
        * L**4.5
    )
    caps = m.actuator_ctrlrange[:, 1]
    sole, _, _ = sole_geometry(m)
    alpha = 1.0 + sole[0, 2] / c[2]
    scale = np.sqrt(s.scale)
    ranges = m.jnt_range[1:]
    speeds = assemble(model(s.key)[0]).vehicle("native").speed * s.hardware.speed / scale
    peak_rates = np.zeros(m.nu)
    small = q[7:].copy()
    large = small.copy()
    angle_max = 0.0
    angular_max = 0.0
    linear_max = 0.0
    offset_max = 0.0
    limit_ticks = 0
    Lfeet = [m.body("foot_" + v).id for v in "lr"]
    start_feet = None
    shift = 0.0
    sole_lift = 0.0
    peak_power = 0.0
    work = 0.0
    demand = np.zeros(m.nu)
    data = np.zeros((n, 12))
    command = 0.0
    out = []
    tilt = np.cos(45 * D2R)
    for i in range(n):
        if i == start:
            d.xfrc_applied[1:, 0] = m.body_mass[1:] * dv / (dt * count)
        elif i == start + count:
            d.xfrc_applied.fill(0.0)
        mj.mj_step1(m, d)
        mj.mj_subtreeVel(m, d)
        x = d.subtree_com[1, 0] - c[0]
        v = d.subtree_linvel[1, 0]
        cp = x + v * T
        u = tau + a * (q[7:] - d.qpos[7:]) - b * d.qvel[6:]
        # The two ankle pitch axes are in effort mode. Before the delayed
        # decision they keep their static feedforward, not a position lock.
        if i >= respond:
            command = np.clip(x + s.gain * cp, -0.84 * back, 0.84 * front)
        u[ankle] = tau[ankle] + command * 0.5 * mg * alpha
        demand = np.maximum(demand, abs(u))
        limit_ticks += int(np.any(abs(u) > caps))
        d.ctrl[:] = np.clip(u, -caps, caps)
        peak_rates = np.maximum(peak_rates, abs(d.qvel[6:]))
        small = np.minimum(small, d.qpos[7:])
        large = np.maximum(large, d.qpos[7:])
        power = np.maximum(d.ctrl * d.qvel[6:], 0.0).sum()
        work += power * dt
        peak_power = max(peak_power, power)
        if start_feet is None:
            start_feet = d.xpos[Lfeet, :2].copy()
        if i % 5 == 0:
            shift = max(shift, norm(d.xpos[Lfeet, :2] - start_feet).max())
            corners = d.xmat[Lfeet, 6:].reshape(2, 3)
            sole_lift = max(sole_lift, np.max(d.xpos[Lfeet, 2] + np.sum(corners * sole, axis=1)))
        if i >= n - round(0.5 * T / dt):
            angle_max = max(angle_max, 2 * np.arccos(min(1.0, abs(d.qpos[3]))) / D2R)
            angular_max = max(angular_max, norm(d.qvel[3:6]) / D2R)
            linear_max = max(linear_max, norm(d.subtree_linvel[1]))
            offset_max = max(offset_max, norm((d.subtree_com[1] - c)[:2]))
        pitch = np.arctan2(-d.xmat[1, 6], d.xmat[1, 8])
        data[i] = [
            dt * (i - start),
            x,
            v,
            cp,
            command,
            pitch / D2R,
            d.qvel[4] / D2R,
            d.ctrl[13],
            d.ctrl[19],
            d.subtree_com[1, 2],
            d.xmat[1, 8],
            d.qpos[2],
        ]
        if store and i % 5 == 0:
            out.append(np.r_[data[i], d.qpos, d.qvel, d.subtree_com[1]])
        if d.xmat[1, 8] < tilt:
            break
        mj.mj_step2(m, d)
    trace = data[: i + 1]
    end = trace[-round(0.5 * T / dt) :]
    if d.warning.number.any():
        raise ArithmeticError("MuJoCo warning")
    fall = bool(i < n - 1)
    margin = float(min((small - ranges[:, 0]).min(), (ranges[:, 1] - large).min()) / D2R)
    recovered = bool(
        not fall
        and angle_max < 0.1
        and angular_max * T < 0.1
        and linear_max * T < 0.01 * L
        and offset_max < 0.01 * L
        and max(peak_rates / speeds) < 1
        and margin > 0
    )
    return (
        dict(
            trigger_s=(respond - start) * dt,
            dv=dv,
            height=c[2],
            advance=trace[:, 1].max(),
            pitch=trace[:, 5].max(),
            cp_max=trace[:, 3].max(),
            cp_at=trace[min(i, respond), 3],
            toe=front,
            demand=max(demand / caps),
            x=abs(end[:, 1]).max(),
            v=abs(end[:, 2]).max(),
            angle=abs(end[:, 5]).max(),
            rate=abs(end[:, 6]).max(),
            went=trace[-1, 0],
            fall=fall,
            recovered=recovered,
            margin_deg=margin,
            max_speed_ratio=max(peak_rates / speeds),
            sat_s=limit_ticks * dt,
            max_ankle_shift_m=shift,
            sole_lift_m=sole_lift,
            T=T,
            real_dt_s=dt,
            hold_angle_deg=angle_max if not fall else None,
            hold_rate_deg_s=angular_max if not fall else None,
            hold_speed_m_s=linear_max if not fall else None,
            hold_offset_m=offset_max if not fall else None,
            peak_power_kW=peak_power * 0.001,
            work_kJ=work * 0.001,
        ),
        trace,
        np.asarray(out),
    )


def experiment(job):
    key, scale, g, hw, delay, dt, folder = job
    s = Challenge(
        key=key,
        scale=scale,
        gravity=g,
        hardware=Hardware(hw, np.sqrt(hw)),
        gain=1.6,
        delta=0.06,
        dt=dt * np.sqrt(G0 / g),
    )
    m = start(s)
    base = tipping(s, m)
    keep = bool(g == G0 and scale == 1 and hw in (1.0, 4.0) and delay in (0.2, 1.0, 1.5) and dt == 0.001)
    tag = f"{key}_x{int(hw)}_delay{round(delay * 10):02d}"
    row, raw, rec = play(s, m, delay * base["T"], extra=14.0, store=keep)
    if keep:
        np.savez_compressed(
            folder / (tag + ".npz"),
            t=rec[:, 0],
            qpos=rec[:, 12:39],
            qvel=rec[:, 39:65],
            com=rec[:, 65:68],
            xi=rec[:, 3],
            command=rec[:, 4],
            pitch=rec[:, 5],
            velocity=rec[:, 2],
            ankle=rec[:, 7:9],
        )
    return dict(
        vehicle=key,
        length_scale=scale,
        gravity=g,
        torque_x=hw,
        speed_x=np.sqrt(hw),
        delay_T=delay,
        id=tag if keep else "",
        **base,
        **{k: v for k, v in row.items() if k not in base},
    )


def main():
    import argparse
    import json
    from concurrent.futures import ProcessPoolExecutor
    from pathlib import Path

    from ..experiment import save_csv
    from .ms_gravity import BIPEDS

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=11)
    p.add_argument("--out", type=Path, default=Path("results/film/balance"))
    args = p.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    cases = [
        (key, scale, g, hw)
        for key in BIPEDS
        for scale, g, hw in (
            (0.1, G0, 1.0),
            (1.0, G0, 1.0),
            (1.0, G0, 4.0),
            (1.0, G0, 16.0),
            (1.0, MOON, 1.0),
            (1.0, MOON, 4.0),
        )
    ]
    with ProcessPoolExecutor(args.workers) as pool:
        runs = list(
            pool.map(experiment, [(*case, n / 10, 0.001, args.out) for case in cases for n in range(20)])
        )
        save_csv(args.out / "delay.csv", runs)
        bounds = []
        extra = []
        for i, case in enumerate(cases):
            batch = runs[i * 20 : (i + 1) * 20]
            first = next((j for j, r in enumerate(batch) if not r["recovered"]), 20)
            last = batch[first - 1] if first else None
            fail = batch[first] if first < 20 else None
            if not last or not fail:
                print("boundary not bracketed", case, [r["recovered"] for r in batch])
                continue
            row = dict(
                vehicle=case[0],
                scale=case[1],
                gravity=case[2],
                torque_x=case[3],
                low_T=last["delay_T"],
                high_T=fail["delay_T"],
                low_s=last["trigger_s"],
                high_s=fail["trigger_s"],
                reentry=sum(int(r["recovered"]) for r in batch[first:]),
                fall_s=last["tip_s"],
                height_m=last["height"],
                T=last["T"],
                dv_m_s=last["dv"],
                first_fail_fell=fail["fall"],
            )
            bounds.append(row)
            extra.extend((*case, d, 0.0005, args.out) for d in (last["delay_T"], fail["delay_T"]))
            print(
                case, first, round(row["low_s"], 3), round(row["high_s"], 3), row["reentry"], flush=True
            )
        fine = list(pool.map(experiment, extra))
        save_csv(args.out / "refined.csv", fine)
        for i, b in enumerate(bounds):
            b.update(low_again=fine[i * 2]["recovered"], high_again=fine[i * 2 + 1]["recovered"])
        save_csv(args.out / "brackets.csv", bounds)
        (args.out / "brackets.json").write_text(json.dumps(bounds, allow_nan=False, indent=2) + "\n")


if __name__ == "__main__":
    main()
