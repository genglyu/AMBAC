"""Mission metrics from measured COM and body velocities, in inertial SI units."""

import numpy as np
from scipy.spatial.transform import Rotation

from . import OUT
from .build import write
from .common import G0, ISP
from .flight import norm
from .mobility import FOLDER, read, table

MIN_SPEED = 2.0
HALF_WINDOW = 0.10


def kinematics(t, v, half=HALF_WINDOW):
    """Central velocity differences over five valve ticks. Endpoints are invalid."""
    k = round(half / (t[1] - t[0]))
    if k < 1 or len(t) <= 2 * k:
        raise ValueError("Not enough velocity samples")
    a = np.zeros_like(v, dtype=float)
    valid = np.zeros(len(v), bool)
    valid[k:-k] = True
    a[k:-k] = (v[2 * k :] - v[: -2 * k]) / (t[2 * k :] - t[: -2 * k])[:, None]
    s = norm(v)
    cross = norm(np.cross(v, a))
    normal = np.divide(cross, s, where=s > 1.0e-7, out=np.zeros_like(s))
    tangent = np.divide(np.sum(a * v, axis=1), s, where=s > 1.0e-7, out=np.zeros_like(s))
    radius = np.divide(s**2, normal, where=normal > 1.0e-7, out=np.full_like(s, np.inf))
    return s, a, tangent, normal, radius, valid


def measure(entry, data, meta):
    t = data["t"]
    dt = t[1]
    active = t <= entry["total_s"] + 1.0e-9
    end = round(entry["total_s"] / dt)
    transfer = round(entry["transfer_s"] / dt)
    include = t <= entry["transfer_s"] + 1.0e-9
    speed, a, tang, normal, r, valid = kinematics(t, data["velocity"])
    values = (speed >= MIN_SPEED) & include & valid
    eligible = values & np.isfinite(r)
    idx = np.flatnonzero(eligible)
    i = int(idx[r[idx].argmin()]) if len(idx) else None
    curvature = dict(
        radius_min_m=None,
        radius_p05_m=None,
        speed_at_min_m_s=None,
        time_at_min_s=None,
        peak_course_rate_deg_s=None,
        qualified_s=float(values.sum() * dt),
    )
    if i is not None:
        # Infinite radii count as straight travel, hence no interpolation with infinity.
        p05 = np.quantile(r[values], 0.05, method="inverted_cdf")
        curvature.update(
            radius_min_m=float(r[i]),
            radius_p05_m=float(p05) if np.isfinite(p05) else None,
            speed_at_min_m_s=float(speed[i]),
            time_at_min_s=float(t[i]),
            peak_course_rate_deg_s=float(np.rad2deg(np.max(speed[idx] / r[idx]))),
        )
    omega = np.rad2deg(norm(data["qvel"][:, 3:6]))
    pos = data["qpos"]
    phi = Rotation.from_quat(pos[[0, end], 3:7], scalar_first=True)
    spin = (phi[0].inv() * phi[1]).magnitude()
    coast = sum(stop["end_s"] - stop["start_s"] for stop in meta.get("coasts", [])[:-1])
    s = entry["transfer_s"]
    row = dict(
        **entry,
        active_control_s=entry["total_s"] - coast,
        intermediate_drift_s=coast,
        observed_s=float(t[-1]),
        mean_transfer_m_s=float(data["arc"][transfer] / s) if s > 0 else None,
        net_rate_m_s=entry["net_m"] / entry["total_s"],
        peak_time_s=float(t[speed.argmax()]) if s > 0 else None,
        peak_accel_m_s2=float(np.max(norm(a[active]))),
        peak_tangential_m_s2=float(np.max(abs(tang[active]))),
        peak_normal_m_s2=float(np.max(normal[active])),
        peak_body_rate_deg_s=float(omega.max()),
        net_body_deg=float(np.rad2deg(spin)),
        integrated_angle_deg=float(np.trapezoid(omega[active], t[active])),
        **curvature,
    )
    if (
        abs(row["speed_m_s"] - speed.max()) > 1.0e-8
        or abs(t[-1] - entry["total_s"] - entry["drift_s"]) > 1.0e-7
    ):
        raise AssertionError("Stale flight summary")
    # Thin the charts only. Retain extrema so cursor values match the report.
    stride = max(1, round(0.04 / dt))
    idx = np.unique(
        np.r_[
            np.arange(0, end, stride),
            end,
            speed.argmax(),
            normal.argmax(),
            omega.argmax(),
            i if i else 0,
        ]
    )
    totals = data["integrals"]
    curves = np.column_stack(
        [
            t,
            speed,
            norm(a),
            normal,
            np.where(eligible, r, 0.0),
            omega,
            totals[:, 9] / (ISP * G0),
            totals[:, 7] * 0.001,
            data["arc"],
            data["com"],
        ]
    )
    return row, curves[idx]


def compute():
    FOLDER.mkdir(parents=True, exist_ok=True)
    flights = OUT / "flights"
    rows = []
    profiles = {}
    for case in read(OUT / "summary.json"):
        name = case["id"]
        path = flights / (name + ".npz")
        if not path.exists() and name.endswith("_fine"):
            continue
        with np.load(path) as z:
            item, profiles[name] = measure(case, z, read(path.with_suffix(".json")))
        rows.append(item)
    write(
        FOLDER / "missions.json",
        dict(
            half_window_s=HALF_WINDOW,
            min_speed_m_s=MIN_SPEED,
            columns=[
                "time_s",
                "speed_m_s",
                "acceleration_m_s2",
                "normal_m_s2",
                "radius_m_or_zero",
                "body_rate_deg_s",
                "propellant_kg",
                "positive_work_kJ",
                "arc_m",
                "x_m",
                "y_m",
                "z_m",
            ],
            cases=rows,
        ),
    )
    table(FOLDER / "missions.csv", rows)
    np.savez_compressed(FOLDER / "profiles.npz", **profiles)
    print(len(rows), "measured missions")
    for row in rows:
        if row["experiment"] in ["range", "vector_fast", "vector_short"]:
            print(
                row["id"],
                *(
                    round(row[k], 4) if row[k] is not None else None
                    for k in [
                        "total_s",
                        "speed_m_s",
                        "mean_transfer_m_s",
                        "radius_min_m",
                        "speed_at_min_m_s",
                        "radius_p05_m",
                        "peak_accel_m_s2",
                        "fuel_kg",
                        "work_kJ",
                    ]
                ),
            )


if __name__ == "__main__":
    compute()
