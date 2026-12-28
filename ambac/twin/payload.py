"""One-shot RX payload experiments, entirely on the analytical chassis.

No hand coordinates or mesh data enter this model. The loaded plant has a
rigid latch. Its replacement plants inherit all instantaneous velocities.
"""

import argparse
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..simulate import _CALLBACK_LOCK
from . import OUT, mechanical
from .build import compile_urdf, num, urdf, write
from .common import D2R, G0, ISP, Joint, fk, unit
from .effort import Vehicle
from .flight import Motor, norm

FOLDER = OUT / "payload"
Q0 = D2R * np.array([28, 20, 30, 82, -8, 17, 0, 60] + [8, 9, 0, 26, 0, 8] * 2)


@dataclass(frozen=True)
class Load:
    shield_kg: float = 3000.0
    rifle_kg: float = 1500.0

    def pieces(self):
        if not (
            self.shield_kg > 0 and self.rifle_kg > 0 and np.isfinite(self.shield_kg + self.rifle_kg)
        ):
            raise ValueError("Specify positive finite payload masses")
        return (
            mechanical.box(self.shield_kg, [0.0, 1.80, -0.62], [4.70, 0.68, 11.0]),
            mechanical.box(self.rifle_kg, [1.63, 0.10, -6.0], [1.30, 0.70, 9.90]),
        )


def articulated_elbow(tree=None):
    """One extra coaxial bearing after left elbow flexion, through the forearm."""
    table = list(mechanical.joints() if tree is None else tree)
    assert table[3].name == "elbow_l" and table[3].link == "fore_l"
    table[3] = replace(table[3], link="elbow_l_bearing")
    table.insert(
        4,
        Joint(
            "elbow_roll_l",
            "elbow_l_bearing",
            "fore_l",
            [0, 0, 0],
            [0, 0, 1],
            [-135, 135],
            220000.0,
            135 * D2R,
        ),
    )
    return tuple(table)


def with_roll(q, angle=0.0):
    return np.insert(q, 4, angle, axis=-1)


def arm_table(q):
    return articulated_elbow() if q.shape[-1] == 21 else mechanical.joints()


def models(load=Load(), output=FOLDER, *, roll=False, rating=1.0):
    """Two URDF trees, and an independent free rigid box after release."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    plate, rifle = load.pieces()
    vehicles = []
    table = articulated_elbow() if roll else mechanical.joints()
    if rating != 1.0:
        if not np.isfinite(rating) or rating <= 0:
            raise ValueError("Expected a positive actuator rating")
        table = tuple(replace(j, speed=rating * j.speed, effort=rating**2 * j.effort) for j in table)
    for stage in ["loaded", "retained"]:
        parts = {"fore_r": [rifle]}
        if stage == "loaded":
            parts["fore_l"] = [plate]
        path = output / (stage + ".urdf")
        urdf(
            "rx78_" + stage,
            mechanical.blocks(parts, table=table),
            mechanical.layout("rx78"),
            path,
            table=table,
        )
        xml = (
            compile_urdf(path)
            .replace('name="collision_fore_r_1"', 'name="rifle"')
            .replace('name="collision_fore_l_1"', 'name="shield"')
        )
        path.with_suffix(".xml").write_text(xml)
        vehicles.append(Vehicle("rx78", model=mj.MjModel.from_xml_string(xml), table=table))
    return *vehicles, free_plate(plate, output)


def free_plate(plate, output):
    """The detached plate is an independent six-DOF, zero-gravity body."""
    root = ET.fromstring(
        '<mujoco model="discarded"><option gravity="0 0 0" integrator="RK4"/><worldbody><body name="shield"><freejoint/></body></worldbody></mujoco>'
    )
    body = root.find("worldbody/body")
    ET.SubElement(
        body,
        "geom",
        name="shield",
        type="box",
        size=num(np.array(plate["size"]) / 2),
        mass=str(plate["mass"]),
    )
    ET.indent(root)
    xml = ET.tostring(root, encoding="unicode") + "\n"
    (output / "shield.xml").write_text(xml)
    return mj.MjModel.from_xml_string(xml)


def freedom(rig, q):
    """Map joint rates to the shield twist in a zero-momentum system.

    The six unactuated generalized momenta are zero. Eliminate the floating
    base rates at this pose by the top rows of the full mass matrix.
    """
    m, d = rig.m, mj.MjData(rig.m)
    d.qpos[7:] = q
    update(m, d)
    M = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, M)
    base = -np.linalg.solve(M[:6, :6], M[:6, 6:])
    g = m.geom("shield").id
    p = d.geom_xpos[g]
    jr, jp = np.zeros((2, 3, m.nv))
    mj.mj_jac(m, d, jp, jr, p, m.geom_bodyid[g])
    jac = np.vstack([jp, jr])
    K = jac[:, 6:] + jac[:, :6] @ base
    R = d.geom_xmat[g].reshape(3, 3)
    return K, p - d.subtree_com[1], R.copy(), M[6:, 6:] + M[6:, :6] @ base


def update(m, d):
    mj.mj_fwdPosition(m, d)
    mj.mj_fwdVelocity(m, d)
    mj.mj_subtreeVel(m, d)
    mj.mj_energyVel(m, d)


def release_rates(rig, q, speed, mode="radial", *, shield_kg=3000.0, penalty=80000.0):
    K, r, R, E = freedom(rig, q)
    if mode == "radial":
        v = unit(r) * speed
        w = np.zeros(3)
    elif mode == "straight":
        v = -R[:, 2] * speed
        w = np.zeros(3)
    elif mode == "swing":
        rate = np.eye(len(q))[1]
        return rate * (speed / norm(K[:3] @ rate))
    elif mode == "balanced":
        # About the retained COM, require the combination of orbital and
        # intrinsic shield angular momentum to cancel. Positions in r are
        # relative to the pre-release COM, hence the mass correction.
        h = rig.m.geom("shield").size
        I = R @ np.diag((h @ h - h * h) / 3.0) @ R.T
        cross = np.cross(r, np.eye(3)).T
        spin = -rig.mass / (rig.mass - shield_kg) * np.linalg.solve(I, cross)
        # The admissible joint rates are linear in shield velocity.
        # A small regularizer discourages very fast light joints. Select
        # the minimum Rayleigh quotient on the sphere of prescribed speed.
        W = np.linalg.solve(10000.0 * np.eye(len(q)) + E, K.T)
        D = W @ np.linalg.solve(K @ W, np.vstack([np.eye(3), spin]))
        ray = unit(r)
        _, U = np.linalg.eigh(D.T @ E @ D + penalty * (np.eye(3) - np.outer(ray, ray)))
        v = U[:, 0] * np.copysign(speed, ray @ U[:, 0])
        return D @ v
    else:
        raise ValueError(mode)
    W = np.eye(len(q)) + E / 25000.0
    weight = np.linalg.solve(W, K.T)
    rates = weight @ np.linalg.solve(K @ weight, np.r_[v, w])
    if norm(K @ rates - np.r_[v, w]) > 1.0e-8:
        raise ValueError("Degenerate release pose")
    return rates


def conserved(m, d):
    P = m.body_mass.sum() * d.subtree_linvel[1]
    H = d.subtree_angmom[1] + np.cross(d.subtree_com[1], P)
    return np.r_[P, H, d.energy[1]]


def held(m, d):
    g = m.geom("shield").id
    R = Rotation.from_matrix(d.geom_xmat[g].reshape(3, 3))
    twist = np.zeros(6)
    mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_GEOM, g, twist, 0)
    return np.r_[d.geom_xpos[g], R.as_quat(scalar_first=True)], np.r_[
        twist[3:], R.inv().apply(twist[:3])
    ]


def split(loaded, d, core, plate):
    """Change topology once. Split in the current world frame, impulse free."""
    p, v = held(loaded.m, d)
    body = mj.MjData(core.m)
    free = mj.MjData(plate)
    body.time = free.time = d.time
    body.qpos[:] = d.qpos
    body.qvel[:] = d.qvel
    free.qpos[:] = p
    free.qvel[:] = v
    update(core.m, body)
    update(plate, free)
    diff = conserved(loaded.m, d) - conserved(core.m, body) - conserved(plate, free)
    com = (core.mass * body.subtree_com[1] + plate.body_mass.sum() * free.qpos[:3]) / loaded.mass
    residual = dict(
        linear_Ns=float(norm(diff[:3])),
        angular_Nms=float(norm(diff[3:6])),
        kinetic_J=float(abs(diff[6])),
        com_m=float(norm(com - d.subtree_com[1])),
    )
    return body, free, residual


def motion(q, rates, t, start, duration):
    """C² rest-to-rest preload and recovery, with a known mid-stroke rate."""
    u = np.polynomial.Polynomial([0.0, 1.0])
    f = 64 * u**3 * (1 - u) ** 3 * (u - 0.5)
    s = np.clip((t - start) / duration, 0.0, 1.0)
    ref = np.array([f(s) * duration, f.deriv()(s), f.deriv(2)(s) / duration])[..., None] * rates
    return SimpleNamespace(q=q + ref[0], dq=ref[1], ddq=ref[2])


def brake_levels(rig, d, remaining, blocked):
    """Cancel spin angular momentum using real one-way RCS pairs only."""
    n = rig.axes(d)
    B = np.column_stack([n, np.cross(d.site_xpos[rig.ids] - d.subtree_com[1], n)]).T
    tau = -d.subtree_angmom[1] / remaining
    cap = rig.cap * rig.aux
    cap[blocked] = 0.0
    if norm(tau) < 1.0e-5:
        return np.zeros(rig.ng)
    demand = np.r_[np.zeros(3), tau * 0.001]
    mat = np.vstack([B, np.ones(rig.ng)])
    for scale in (1.0, 0.8, 0.6, 0.4, 0.2, 0.1, 0.05):
        w = demand * scale
        try:
            return 1000 * rig.lp.solve(rig.cost, mat, np.r_[w, 0.0], np.r_[w, rig.bank * 0.001], cap)
        except ValueError:
            pass
    raise ValueError("RCS cannot deliver the braking moment")


def simulate(
    plants,
    mode="radial",
    speed=1.6,
    q=Q0,
    *,
    dt=0.004,
    start=0.8,
    duration=2.0,
    coast=4.0,
    brake=0.0,
    wait=0.0,
    blocked=(),
    penalty=80000.0,
    trajectory=None,
    rates=None,
    release_offset_s=0.0,
):
    """Hold, sweep, change topology once if requested, recover, float freely."""
    loaded, core, plate = plants
    rig = loaded
    if mode == "aimed" and rates is None:
        raise ValueError("Aimed release needs an explicit release rate solution")
    if speed < 0 or mode not in ("radial", "straight", "swing", "keep", "passive", "balanced", "aimed"):
        raise ValueError("Check mode and release speed")
    do_split = mode != "keep"
    clocks = np.array([start, duration / 2, brake, coast, 0.04, wait]) / dt
    if min(clocks) < 0 or abs(clocks - clocks.round()).max() > 1.0e-7 or min(duration, coast, dt) <= 0:
        raise ValueError("Choose a step that divides all clocks")
    n0, half, nb, nf, period, nw = clocks.round().astype(int)
    offset = release_offset_s / dt
    if not np.isfinite(offset) or abs(offset - round(offset)) > 1.0e-7 or abs(offset) >= half:
        raise ValueError("Release must be inside the swing and on the integration clock")
    if not do_split and offset:
        raise ValueError("A retained shield has no release time")
    mid = n0 + half
    event = mid + round(offset)
    end = mid + half
    cut = end + nw + nb
    N = cut + nf + 1
    t = np.arange(N) * dt
    rates = (
        rates
        if rates is not None
        else release_rates(
            loaded,
            q,
            speed,
            mode if mode not in ["keep", "passive"] else "radial",
            shield_kg=plate.body_mass.sum(),
            penalty=penalty,
        )
    )
    if mode == "passive":
        rates.fill(0.0)
    times = np.arange(2 * N - 1) * (dt * 0.5)
    ref = motion(q, rates, times, start, duration) if trajectory is None else trajectory(times)
    for m in (rig.m, core.m, plate):
        m.opt.timestep = dt
    d = mj.MjData(rig.m)
    d.qpos[7:] = ref.q[0]
    update(rig.m, d)
    d.qpos[:3] -= d.subtree_com[1]
    motor = Motor(rig, ref, dt)
    motor.moment_origin = np.zeros(3)
    free = None
    z = {
        k: np.empty((N, l))
        for k, l in dict(
            qpos=rig.m.nq,
            qvel=rig.m.nv,
            shield=7,
            twist=6,
            com=3,
            retained_com=3,
            momentum=7,
            spin=3,
            integrals=10,
            tau=rig.m.nu,
            u=rig.ng,
        ).items()
    }
    mass_p = plate.body_mass.sum()
    z["t"] = t
    z["q_cmd"] = ref.q[::2]
    jump = None
    blocked = np.isin(rig.names, list(blocked))
    with _CALLBACK_LOCK:
        previous = mj.get_mjcb_control()
        try:
            for i in range(N):
                update(rig.m, d)
                if i == event and do_split:
                    d, free, jump = split(rig, d, core, plate)
                    rig = core
                    motor.rig = rig
                if i == cut:
                    d.qfrc_applied.fill(0.0)
                    d.ctrl.fill(0.0)
                    motor.levels.fill(0.0)
                if end + nw <= i < cut and (i - end - nw) % period == 0:
                    motor.levels = brake_levels(rig, d, (cut - i) * dt, blocked)
                if free is not None:
                    update(plate, free)
                    z["momentum"][i] = conserved(rig.m, d) + conserved(plate, free)
                    z["shield"][i], z["twist"][i] = free.qpos, free.qvel
                    z["com"][i] = (core.mass * d.subtree_com[1] + mass_p * free.qpos[:3]) / loaded.mass
                else:
                    z["momentum"][i] = conserved(rig.m, d)
                    z["shield"][i], z["twist"][i] = held(rig.m, d)
                    z["com"][i] = d.subtree_com[1]
                z["retained_com"][i] = (
                    loaded.mass * z["com"][i] - mass_p * z["shield"][i, :3]
                ) / core.mass
                z["qpos"][i] = d.qpos
                z["qvel"][i] = d.qvel
                z["spin"][i] = d.subtree_angmom[1]
                z["integrals"][i] = motor.total
                z["u"][i] = motor.levels
                z["tau"][i] = 0.0
                if i == N - 1:
                    break
                motor.sub = 0
                motor.step = i
                mj.set_mjcb_control(motor if i < cut else None)
                mj.mj_step(rig.m, d)
                mj.set_mjcb_control(None)
                if i < cut:
                    if motor.sub != 4:
                        raise AssertionError("Expected RK4")
                    z["tau"][i] = motor.tau
                if free is not None:
                    mj.mj_step(plate, free)
            if np.any(d.warning.number) or (free is not None and np.any(free.warning.number)):
                raise ArithmeticError("Simulation warning")
        finally:
            mj.set_mjcb_control(previous)
    total = z["integrals"]
    diff = z["momentum"][:, :6] - total[:, :6]
    energy = z["momentum"][:, 6] - total[:, 6] - total[:, 8]
    R = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
    rel = z["shield"][:, :3] - z["retained_com"]
    w = z["twist"][event, 3:]
    vel = z["twist"][event, :3]
    lo, hi = rig.range
    res = np.min(np.minimum(hi - z["qpos"][:, 7:], z["qpos"][:, 7:] - lo) / (hi - lo))
    info = dict(
        mode=mode,
        step_s=dt,
        release_s=float(t[event]) if do_split else None,
        mid_s=float(t[mid]),
        start_s=start,
        sweep_end_s=float(t[end]),
        brake_s=brake,
        wait_s=wait,
        cut_s=float(t[cut]),
        total_s=float(t[-1]),
        gross_kg=loaded.mass,
        retained_kg=rig.mass,
        shield_kg=mass_p,
        shield_penalty_kg=penalty if mode == "balanced" else None,
        q0_deg=(ref.q[0] / D2R).tolist(),
        rates_deg_s=(rates / D2R).tolist(),
        release_error=jump,
        shield_speed_m_s=norm(vel),
        shield_spin_deg_s=norm(w) / D2R,
        shield_velocity=vel.tolist(),
        mid_spin_Nms=norm(z["spin"][event]),
        retained_speed_m_s=norm((z["retained_com"][-1] - z["retained_com"][cut]) / coast),
        separation_m=norm(rel[-1]) - norm(rel[event]),
        cut_spin_Nms=norm(z["spin"][cut]),
        free_drift_deg=float((R[cut].inv() * R[cut:]).magnitude().max() / D2R),
        net_turn_deg=float((R[0].inv() * R[cut]).magnitude() / D2R),
        final_rate_deg_s=norm(z["qvel"][-1, 3:6]) / D2R,
        peak_joint_rate_ratio=motor.peak_rate,
        peak_torque_ratio=motor.effort_frac,
        peak_power_kW=motor.peak_watts * 0.001,
        work_kJ=total[-1, 7] * 0.001,
        fuel_kg=total[-1, 9] / (ISP * G0),
        com_excursion_m=norm(z["com"]).max(),
        balance_Ns=norm(diff[:, :3]).max(),
        balance_Nms=norm(diff[:, 3:]).max(),
        balance_J=abs(energy).max(),
        joint_reserve=res,
        max_tracking_deg=abs(z["qpos"][:cut, 7:] - ref.q[::2][:cut]).max() / D2R,
    )
    return z, info


def load_frames(z, load):
    """Equipment boxes in chassis coordinates, including the free shield."""
    shield, rifle = load.pieces()
    p = z["qpos"]
    R = Rotation.from_quat(p[:, 3:7], scalar_first=True).inv()
    center = R.apply(z["shield"][:, :3] - p[:, :3])
    A = (R * Rotation.from_quat(z["shield"][:, 3:], scalar_first=True)).as_matrix()
    q = p[:, 7:]
    a, B = fk(arm_table(q), q)["fore_r"]
    return dict(shield=(center, A, shield["size"]), rifle=(a + B @ rifle["center"], B, rifle["size"]))


def inspect(z, d, load=Load()):
    from .clearance import audit

    extra = load_frames(z, load)
    q = z["qpos"][:, 7:]
    return audit("rx78", q, z["u"] > 0.0001, extra=extra, table=arm_table(q))


def verification(z, d, load):
    checked = inspect(z, d, load)
    event = round((d["release_s"] if d["release_s"] is not None else d["mid_s"]) / d["step_s"])
    fall = d["release_error"]
    # Angular momentum about the retained COM, decomposed at the latch.
    m = load.shield_kg
    a = z["shield"][event, :3] - z["retained_com"][event]
    orbital = np.cross(a, m * z["twist"][event, :3])
    size = np.array(load.pieces()[0]["size"])
    inertia = m * (size @ size - size**2) / 12.0
    own = Rotation.from_quat(z["shield"][event, 3:], scalar_first=True).apply(
        inertia * z["twist"][event, 3:]
    )
    if fall:
        d["orbital_Nms"] = orbital.tolist()
        d["intrinsic_Nms"] = own.tolist()
        d["split_spin_error_Nms"] = float(norm(z["spin"][event] + orbital + own))
    d["checks"] = checked
    d["stable"] = bool(d["free_drift_deg"] < 0.01 and d["final_rate_deg_s"] < 0.01)
    d["passed"] = bool(
        checked["passed"]
        and d["balance_Ns"] < 0.1
        and d["balance_Nms"] < 0.1
        and d["balance_J"] < 0.1
        and min(d["joint_reserve"], 1 - d["peak_joint_rate_ratio"], 1 - d["peak_torque_ratio"]) >= 0
        and d["max_tracking_deg"] < 0.002
        and d["com_excursion_m"] < 1.0e-5
        and (not fall or (max(fall.values()) < 1.0e-5 and d["split_spin_error_Nms"] < 0.1))
    )
    return d


CASES = {
    "passive": dict(mode="passive"),
    "keep": dict(mode="keep"),
    "swing": dict(mode="swing"),
    "brake": dict(mode="swing", brake=2.0),
    "radial": dict(mode="radial"),
    "balanced": dict(mode="balanced"),
}
# These are negative controls. Once the proxies touch, free flight is invalid.
REJECTED = {"straight": dict(mode="straight"), "low_work": dict(mode="balanced", penalty=0.0)}


def trial(plants, load, name, args, *, dt=0.002, output=None):
    z, info = simulate(plants, dt=dt, **args)
    info["name"] = name
    verification(z, info, load)
    if not info["checks"]["passed"]:
        bad = info["checks"]
        info["invalid_from_s"] = float(min([*bad["plume"].values(), *bad["body"].values()]) * dt)
    if output is not None and info["passed"]:
        np.savez_compressed(output / (name + ".npz"), **z)
    print(
        f"{name:10s} {load.shield_kg:.0f} kg {dt:g}s  {info['work_kJ']:.3f} kJ  {info['fuel_kg']:.3f} kg  drift {info['free_drift_deg']:.3g} deg  {info['passed']}",
        flush=True,
    )
    return info


def suite(output=FOLDER):
    import csv
    import tempfile

    output = Path(output)
    load = Load()
    plants = models(load, output)
    cases = {k: trial(plants, load, k, v, output=output) for k, v in CASES.items()}
    rejected = {k: trial(plants, load, k, v) for k, v in REJECTED.items()}
    fine = {k: trial(plants, load, k, v, dt=0.001) for k, v in CASES.items()}
    sensitivity = []
    with tempfile.TemporaryDirectory() as t:
        for mass in (1500.0, 4500.0, 6000.0):
            cargo = Load(mass)
            m = models(cargo, t)
            for k in ("radial", "balanced", "swing", "brake"):
                sensitivity.append(trial(m, cargo, k, CASES[k]))
    results = dict(
        pieces=load.pieces(), cases=cases, rejected=rejected, half_step=fine, sensitivity=sensitivity
    )
    write(output / "study.json", results)
    keys = [
        "name",
        "shield_kg",
        "step_s",
        "gross_kg",
        "retained_kg",
        "shield_speed_m_s",
        "shield_spin_deg_s",
        "retained_speed_m_s",
        "separation_m",
        "mid_spin_Nms",
        "cut_spin_Nms",
        "net_turn_deg",
        "free_drift_deg",
        "final_rate_deg_s",
        "peak_joint_rate_ratio",
        "peak_torque_ratio",
        "work_kJ",
        "fuel_kg",
        "cut_s",
        "joint_reserve",
        "balance_Ns",
        "balance_Nms",
        "balance_J",
        "stable",
        "passed",
    ]
    with (output / "study.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows([*cases.values(), *fine.values(), *sensitivity])
    if not all(x["passed"] for x in [*cases.values(), *fine.values()]):
        raise ArithmeticError("A release case failed verification")
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--mode", choices=CASES)
    parser.add_argument("--shield", type=float, default=3000.0, help="shield mass in kg")
    parser.add_argument("--rifle", type=float, default=1500.0, help="rifle mass in kg")
    parser.add_argument("--speed", type=float, default=1.6)
    parser.add_argument("--step", type=float, default=0.002)
    args = parser.parse_args()
    if args.mode:
        dest = args.out or OUT / "custom_payload"
        cargo = Load(args.shield, args.rifle)
        experiment = trial(
            models(cargo, dest),
            cargo,
            args.mode,
            dict(**CASES[args.mode], speed=args.speed),
            dt=args.step,
            output=dest,
        )
        write(dest / (args.mode + ".json"), experiment)
        if not experiment["passed"]:
            raise SystemExit("Rejected by geometry or dynamics checks. See the JSON diagnostic.")
    else:
        suite(args.out or FOLDER)
