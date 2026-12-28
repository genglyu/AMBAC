"""Directional sky test on free MuJoCo states, plus an independent ray cross-check."""

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .directions import axes
from .experiment import save_csv
from .omni import move
from .omni_feedback import guided
from .omni_map import GUARD, STANCES, make, radial, read_map
from .origin_study import write_json
from .spatial import quaternion, rotation
from .verniers import OUT, unit


def record(s):
    return {
        k: s.get(k)
        for k in (
            "total_s",
            "fuel_kg",
            "work_kJ",
            "peak_angle_deg",
            "hold_position_m",
            "hold_velocity_m_s",
            "hold_error_deg",
            "hold_rate_deg_s",
            "torque_Nm",
            "rate_deg_s",
            "H_error_Nms",
            "P_error_Ns",
            "peak_supply_kN",
            "clearance_m",
            "plume_lower_m",
            "arrived",
        )
    }


def drift(job):
    name, az, el, n, q = job
    start = rotation(q)
    delta = start.apply(np.array(n) * 0.20)
    so = read_map(name)
    f = move(name, vector=delta, warm=False, start=start)
    s = f.stats
    rho = radial(np.array(so["force_planes"]), np.stack([n, -n]))
    predicted = s["prep_s"] + np.sqrt(24 * np.sum(1.0 / rho))
    error = abs(s["total_s"] - predicted)
    if error > 1.0e-6:
        raise AssertionError("Schedule vs hull discrepancy")
    return dict(
        pose=name,
        az=az,
        el=el,
        qw=q[0],
        qx=q[1],
        qy=q[2],
        qz=q[3],
        dx=delta[0],
        dy=delta[1],
        dz=delta[2],
        time_error_s=error,
        **record(s),
    )


def mixed(job):
    i, q, vector, aim, fault = job
    # Same random six-dimensional command, first nominal then with a disabled valve.
    start = rotation(q)
    f = guided("standby", start.apply(vector), aim, start=start, fault=fault, strict=False)
    s = f.stats
    return dict(
        trial=i,
        fault=fault,
        qw=q[0],
        qx=q[1],
        qy=q[2],
        qz=q[3],
        dx=vector[0],
        dy=vector[1],
        dz=vector[2],
        yaw=aim[0],
        pitch=aim[1],
        roll=aim[2],
        lost_Ns=s["lost_Ns"],
        clipped=s["clipped"],
        error_mm=s["error_mm"],
        error_deg=s["error_deg"],
        **record(s),
    )


def rays(job):
    key, mount = job
    rig, _ = make(mount)
    g = rig.geometry(np.array(read_map(key, mount)["q"]), extra=GUARD)
    tested = 0
    for i in np.flatnonzero(g.clear):
        z = -g.force[:, i]
        x = unit(np.cross(z, np.eye(3)[abs(z).argmin()]))
        y = np.cross(z, x)
        a = np.arange(144)[:, None] * np.pi / 72
        directions = [z[None]]
        for half in (2.5, 5.0):
            directions.append(z + np.tan(np.deg2rad(half)) * (np.cos(a) * x + np.sin(a) * y))
        for ray in np.vstack(directions):
            if mj.mj_ray(rig.m, rig.d, g.positions[i], ray, None, 1, -1, None) >= 0.0:
                raise AssertionError(f"Unexpected ray hit {key}, {mount}, {i}")
            tested += 1
    return tested


def summary(a):
    hi = {
        k: max(r[k] for r in a)
        for k in (
            "hold_position_m",
            "hold_velocity_m_s",
            "hold_error_deg",
            "hold_rate_deg_s",
            "peak_supply_kN",
        )
    }
    return dict(count=len(a), arrived=sum(r["arrived"] for r in a), maximum=hi)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=10)
    p.add_argument("--count", type=int, default=48)
    args = p.parse_args()
    seed = 91822
    rng = np.random.default_rng(seed)
    starts = [quaternion(Rotation.random(random_state=rng)) for _ in axes()]
    points = [
        (name, az, el, n, q)
        for name in ("rapid", "standby")
        for (az, el, n), q in zip(axes(), starts, strict=True)
    ]
    tracks = []
    for j in range(args.count):
        q = quaternion(Rotation.random(random_state=rng))
        v = unit(rng.normal(size=3)) * 0.20
        aim = Rotation.from_rotvec(unit(rng.normal(size=3)) * np.deg2rad(rng.uniform(1, 8))).as_euler(
            "ZYX", degrees=True
        )
        tracks.extend([(j, q, v, aim, f) for f in (False, True)])
    with ProcessPoolExecutor(args.workers) as pool:
        count = sum(pool.map(rays, [(n, m) for n in STANCES for m in ("arm", "collar")]))
        print("rays", count, flush=True)
        actual = list(pool.map(drift, points))
        save_csv(OUT / "sky.csv", actual)
        print("translations", len(actual), flush=True)
        data = list(pool.map(mixed, tracks))
        save_csv(OUT / "mixed.csv", data)
    out = dict(
        seed=seed,
        rays=count,
        translations=summary(actual),
        nominal=summary([r for r in data if not r["fault"]]),
        fault=summary([r for r in data if r["fault"]]),
        affected=sum(r["lost_Ns"] > 1.0e-5 for r in data),
        saturations=sum(r["clipped"] > 0 for r in data),
    )
    with (OUT / "times.csv").open() as f:
        for row in csv.DictReader(f):
            n = row["stance"]
            if row["mount"] != "arm" or n not in ("rapid", "standby"):
                continue
            batch = [x for x in actual if x["pose"] == n]
            max_time = max(x["total_s"] for x in batch)
            upper = float(row["cold_20cm_s"])
            if max_time > upper + 1.0e-6:
                raise AssertionError("Exceeded analytic worst-case stopping time")
            out[n] = dict(**summary(batch), max_point_s=max_time, bound_s=upper)
    write_json(OUT / "audit.json", out)
    print(out)


if __name__ == "__main__":
    main()
