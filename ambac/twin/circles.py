"""One full fixed-heading horizontal turn, initialized with a tangent speed.

A turn of the velocity vector must not be confused with a change in attitude.
Here the trunk and all joints are held. The total thrust must stay normal to
the trajectory. The controllers track the circle in a free MuJoCo rollout.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.interpolate import BSpline
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from .build import write
from .clearance import audit
from .common import D2R, unit
from .effort import Vehicle
from .envelope import Envelope, safe_limits
from .flight import PERIOD, flight, norm
from .guard import GUARDS
from .mobility import FOLDER, LAYOUTS, LOADS, PROFILES, instance, read, table, tag
from .morphology import SPECS, Prototype
from .path import Ref
from .vector import Limits, clips

TAU = 2.0 * np.pi


class Ring:
    def __init__(self, q, speed):
        self.q = q
        self.speed = speed

    def sample(self, t, T):
        u = np.atleast_1d(t) * (TAU / T)
        x, y, o = np.sin(u), np.cos(u), np.zeros_like(u)
        r = self.speed * T / TAU
        p = r * np.column_stack([x, 1.0 - y, o])
        v = self.speed * np.column_stack([y, x, o])
        a = self.speed * (TAU / T) * np.column_stack([-x, y, o])
        q = np.broadcast_to(self.q, (len(t), len(self.q)))
        return Ref(p, v, a, Rotation.identity(len(t)), p * 0.0, p * 0.0, q, q * 0.0, q * 0.0)


class Periodic:
    """Periodic C² steering. Limit each control-point difference, seam included."""

    def __init__(self, e, commands, seconds):
        r = e.rig
        limits = Limits()
        self.ids = ids = e.ids
        self.limit = np.where(r.main[ids], limits.main_deg_s, limits.leg_deg_s) * D2R
        self.basis = np.swapaxes(e.mount[ids], 1, 2) @ e.axis[ids]
        forces = e.unpack(commands)[:, ids]
        # Weight the interpolated angles with emitted force, allowing a
        # smooth handoff between neighbouring jets while unlit.
        a = gaussian_filter1d(forces, len(forces) / 240.0, axis=0, mode="wrap")
        local = np.einsum("pjk,tpj->tpk", e.axis[ids], a)
        coeff = local[:, :, :2] / (np.maximum(0.0, local[:, :, 2:]) + r.cap[ids, None] * 0.0001)
        coeff = clips(coeff, np.tan(e.half[ids] * D2R))
        N = len(coeff)
        self.duration = seconds
        allowed = self.limit * seconds / N
        for _ in range(3):
            for j in range(N):
                coeff[j] = coeff[j - 1] + clips(coeff[j] - coeff[j - 1], allowed)
            for j in range(N - 1, -1, -1):
                k = (j + 1) % N
                coeff[j] = coeff[k] + clips(coeff[j] - coeff[k], allowed)
        self.max_derivative = norm(coeff - np.roll(coeff, 1, axis=0)).max(0) * N
        wrap = np.vstack([coeff[-1:], coeff, coeff[:2]])
        self.curve = BSpline(np.arange(-3, N + 4) / N, wrap, 3)

    def directions(self, t):
        a = self.curve(np.clip(np.atleast_1d(t) / self.duration, 0.0, 1.0))
        return np.einsum(
            "pji,tpi->tpj", self.basis, unit(np.concatenate([a, np.ones((*a.shape[:2], 1))], axis=2))
        )


def plan(e, speed, utilization, n=360):
    r = e.rig
    if (e.half < 0.0).any():
        raise ValueError("Turn study needs unobstructed ports")
    ring = Ring(e.q, speed)
    a = ring.sample(np.arange(n) / n, 1.0).a / (speed * TAU)
    values = np.empty(n)
    commands = np.empty((n, e.N))
    for i, v in enumerate(a):
        values[i], commands[i] = e.ray(v)
    checks = e.check(a, values, commands)
    weak = float(values.min() * 1000.0 / r.mass)
    ideal = TAU * speed / weak
    limit = ideal / utilization
    if len(e.ids):
        program = Periodic(e, commands, limit)
        r.steering = program
        N = 4 * n
        dirs = program.directions(limit * np.arange(N) / N)
        need = 0.0
        for d, x in zip(dirs, ring.sample(np.arange(N) / N, 1.0).a / (speed * TAU), strict=True):
            r.steering_axes = d
            need = max(need, r.allocate(r.at(e.q, accel=x), peak=True)[1])
        r.steering_axes = None
        limit = max(
            limit,
            TAU * speed * need / utilization,
            float(np.max(program.max_derivative / program.limit)),
        )
    T = float(np.ceil(limit / (PERIOD * 4)) * PERIOD * 4)
    if len(e.ids):
        program.duration = T
    return (
        ring,
        T,
        dict(ideal_a_upper=weak, ideal_a_lower=weak * np.cos(np.pi / n), grid_n=n, checks=checks),
    )


def field(key, pose, delay):
    if key in SPECS:
        with TemporaryDirectory() as tmp:
            p = Prototype(key).compile(Path(tmp))
        q = p.configuration(pose)
        p.clearance([q])
        r = p.rig()
    else:
        r, q, free = instance(key, pose)
        if free is not None:
            raise ValueError("A free shield cannot be frozen into a circular trajectory")
    half, _ = safe_limits(r, q, delay)
    blocked = [r.names[i] for i in np.flatnonzero(half < 0.0)]
    if blocked:
        if key in SPECS:
            r = p.rig(blocked=blocked)
        else:
            r = Vehicle(r.key, r.variant, blocked, model=r.m, table=r.table)
    return Envelope(r, q, delay)


def circle(job):
    key, pose, delay, speed, use, resolution = job
    e = field(key, pose, delay)
    ring, T, ideal = plan(e, speed, use)

    def initial(m, d):
        d.qvel[0] = speed

    r = e.rig
    z, info = flight(
        r,
        ring,
        T,
        resolution=resolution,
        settle=0.0,
        coast=0.0,
        preload=initial,
        reserve=min(1.0, use + 0.02),
    )
    speed_error = float(abs(norm(z["velocity"]) - speed).max())
    radius = T * speed / TAU
    radius_error = float(abs(norm(z["com"] - [0.0, radius, 0.0]) - radius).max())
    steer = None
    report = {}
    if r.steering is not None:
        p = r.steering
        steer = {j: z["gimbal"][:, i] for i, j in enumerate(p.ids)}
        angle = np.arccos(np.clip((z["gimbal"] * p.basis[:, :, 2]).sum(axis=2), -1.0, 1.0))
        rate = 2.0 * np.arcsin(norm(np.diff(z["gimbal"], axis=0)) * 0.5) / info["step_s"]
        report = dict(
            bound_deg_s=(p.max_derivative / T / D2R).tolist(),
            max_rate_deg_s=(rate.max(0) / D2R).tolist(),
            max_angle_deg=(angle.max(0) / D2R).tolist(),
            lead_s=float(np.max(angle[0] / p.limit)),
        )
        if (
            max(
                (p.max_derivative / T - p.limit).max(),
                (angle.max(0) / D2R - e.half[p.ids]).max(),
                (rate.max(0) - p.limit).max(),
            )
            > 1.0e-6
        ):
            raise AssertionError("Nozzle limit")
    if key in SPECS or pose in LOADS:
        # At fixed q every allowable nozzle axis has already passed the
        # full swept-volume check, including payload box geometry.
        dq = float(abs(z["qpos"][:, 7:] - e.q).max())
        check = dict(
            passed=bool(dq < 1.0e-8 and not (e.half < 0.0).any()),
            frozen_error_rad=dq,
            excluded=list(r.blocked),
            restrictions=e.obstructions,
        )
    else:
        check = audit(r.key, z["qpos"][:, 7:], z["u"] > 0.0001, steering=steer)
    headings = np.unwrap(np.arctan2(z["velocity"][:, 1], z["velocity"][:, 0]))
    if np.any(np.diff(headings) <= 0):
        raise ArithmeticError("Invalid heading")
    turn_times = np.interp([np.pi / 2, np.pi], headings, z["t"])
    end_error = float(norm(z["com"][-1] - z["com"][0]))
    velocity_error = float(norm(z["velocity"][-1] - z["velocity"][0]))
    heading_error = float(abs(headings[-1] - TAU) / D2R)
    name = tag(key, pose, delay)
    selected = (
        "path_error_deg",
        "energy_error_J",
        "H_error_Nms",
        "P_error_Ns",
        "fuel_kg",
        "jet_frac",
        "torque_frac",
        "step_s",
    )
    result = dict(
        id=name,
        key=key,
        pose=pose,
        vector=bool(delay),
        speed_m_s=speed,
        utilization=use,
        radius_m=radius,
        accel_m_s2=speed**2 / radius,
        turn90_s=float(turn_times[0]),
        turn180_s=float(turn_times[1]),
        lap_s=T,
        radius_error_m=radius_error,
        speed_error_m_s=speed_error,
        end_error_m=end_error,
        end_velocity_error_m_s=velocity_error,
        final_heading_error_deg=heading_error,
        geometry=check,
        gimbal=report,
        **ideal,
        **{k: info[k] for k in selected},
    )
    result["passed"] = bool(
        check["passed"]
        and radius_error < 0.002
        and end_error < 0.002
        and speed_error < 0.001
        and velocity_error < 0.001
        and heading_error < 0.001
        and info["path_error_deg"] < 0.001
    )
    folder = FOLDER / "circles"
    folder.mkdir(exist_ok=True, parents=True)
    prefix = name + ("_fine" if resolution > 1 else "")
    write(folder / (prefix + ".json"), result)
    if resolution == 1:
        sample = {
            k: z[k][::4]
            for k in ["t", "com", "velocity", "force", "integrals", "u", "qpos", "moment", "gimbal"]
            if k in z
        }
        np.savez_compressed(folder / (name + ".npz"), **sample)
    print(
        name,
        resolution,
        "R",
        round(radius, 3),
        "90deg",
        round(turn_times[0], 4),
        "error mm",
        round(radius_error * 1000, 5),
        "kg",
        round(info["fuel_kg"], 2),
        result["passed"],
        flush=True,
    )
    return result


def study(workers=8, speed=3.0, use=0.9, reuse=False):
    jobs = [(k, p, d, speed, use, 1) for k in LAYOUTS for p in PROFILES for d in (0.0, 0.5)]
    jobs.extend((k, "steered", 0.5, speed, use, 2) for k in LAYOUTS)
    jobs.extend(
        ("rx78", p, d, speed, use, 1)
        for p in ("loaded", "retained", "bare", *GUARDS)
        for d in (0.0, 0.5)
    )
    jobs.extend(("rx78", k, 0.5, speed, use, 2) for k in GUARDS)
    jobs.extend((k, "ready", d, speed, use, 1) for k in SPECS for d in (0.0, 0.5))
    jobs.extend((k, "ready", 0.5, speed, use, 2) for k in SPECS)
    jobs.extend(("oggo", p, 0.5, speed, use, 1) for p in ("diagonal", "split", "up", "diverge"))

    def cached(job):
        name = tag(*job[:3]) + ("_fine" if job[-1] > 1 else "")
        path = FOLDER / "circles" / (name + ".json")
        if not reuse or not path.exists():
            return False
        a = read(path)
        return a["speed_m_s"] == speed and a["utilization"] == use and a["passed"]

    with ProcessPoolExecutor(workers) as pool:
        list(pool.map(circle, [job for job in jobs if not cached(job)]))
    rows = [
        read(FOLDER / "circles" / (tag(*job[:3]) + ("_fine" if job[-1] > 1 else "") + ".json"))
        for job in jobs
    ]
    write(FOLDER / "circles.json", rows)
    table(FOLDER / "circles.csv", rows, [k for k, v in rows[0].items() if not isinstance(v, dict)])
    if not all(r["passed"] for r in rows):
        raise ArithmeticError("Turn verification")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--speed", type=float, default=3.0)
    ap.add_argument("--use", type=float, default=0.90)
    ap.add_argument("--reuse", action="store_true")
    a = ap.parse_args()
    if not 0.25 <= a.speed <= 20.0 or not 0.1 <= a.use <= 0.98:
        ap.error("Check speed and utilization")
    study(a.workers, a.speed, a.use, a.reuse)
