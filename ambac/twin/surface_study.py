"""Support, takeoff, ballistic attitude control and landing in the same plant."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict

import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .clearance import audit
from .common import D2R
from .flight import norm
from .mechanical import GROSS, limits
from .mobility import table
from .surface import FOLDER, FOOT, MOON, Jump, Transfer, run, xml

BASE_STEP = 0.00025
STEPS = (0.001, 0.0005, BASE_STEP, BASE_STEP / 2.0)
CASES = {
    "shift": Transfer(),
    "shift_slow": Transfer(swing=4.5),
    "jump": Jump(),
    "left": Jump(yaw=10.0),
    "right": Jump(yaw=-10.0),
    "wide": Jump(yaw=15.0, amplitude=1.3, toe_knee=72.0, v=2.27, drive=0.54, delay_air=0.12),
    "clear": Jump(
        yaw=15.0, amplitude=1.3, toe_knee=72.0, v=2.32, drive=0.53, delay_air=0.17, extend=0.31
    ),
    "low": Jump(yaw=10.0, g=0.5 * MOON, dip=3.8),
    "high": Jump(yaw=2.0, g=2.0 * MOON, amplitude=0.48, extend=0.24, delay_air=0.14),
    "slick": Jump(yaw=10.0, mu=0.25),
}


def contiguous(y):
    edges = np.flatnonzero(np.diff(np.r_[False, y, False].astype(int)))
    return edges.reshape(-1, 2)


def sole_margins(feet, basis, points, pad=FOOT):
    """Signed distance to the tightest supporting line of both projected soles.

    Use every pair of the eight *actual* corners to construct the halfspaces.
    The soles may have independent pitch, roll and yaw. The full footprint
    here describes the stance geometry, not a guarantee of stability under
    acceleration or the active contact area of a rocking foot.
    """
    corners = np.array([(a, b) for a in (-1.0, 1.0) for b in (-1.0, 1.0)]) * pad
    vertices = (feet[:, :, None, :2] + corners @ basis[:, :, :2, :2].swapaxes(2, 3)).reshape(-1, 8, 2)
    result = np.full(points.shape[:2], np.inf)
    for i, j in zip(*np.triu_indices(8, 1), strict=True):
        delta = vertices[:, j] - vertices[:, i]
        length = norm(delta)
        n = delta[:, ::-1] * [1.0, -1.0] / np.maximum(length, 1.0e-12)[:, None]
        shift = np.einsum("ni,ni->n", vertices[:, i], n)
        side = np.einsum("nki,ni->nk", vertices, n) - shift[:, None]
        test = np.einsum("nki,ni->nk", points, n) - shift[:, None]
        for mask, sign in [(side.min(1) >= -1.0e-10, 1.0), (side.max(1) <= 1.0e-10, -1.0)]:
            inside = mask & (length > 1.0e-10)
            result[inside] = np.minimum(result[inside], sign * test[inside])
    if not np.isfinite(result).all():
        raise ArithmeticError("Degenerate support polygon")
    return result


def summary(key, s, z, peak, *, craft=None, speed_scale=1.0):
    t = z["t"]
    dt = t[1]
    x, v, H = z["com"], z["velocity"], z["H"]
    q, dq = z["qpos"], z["qvel"]
    F = np.stack([z["force_l"], z["force_r"]], axis=1)
    N = F[:, :, 2]
    mass = GROSS
    pad = FOOT
    if craft is not None:
        from .surface import sole_geometry

        vehicle = craft.vehicle("native")
        mass = vehicle.mass
        pad = sole_geometry(vehicle.m)[1]
    mg = mass * s.g
    R = Rotation.from_quat(q[:, 3:7], scalar_first=True)
    euler = R.as_euler("ZYX", degrees=True)
    cop = z["cop"]
    feet = z["feet"].reshape(-1, 2, 3)
    basis = z["soles"].reshape(-1, 2, 3, 3)
    margins, com_margin = sole_margins(feet, basis, np.stack([cop[:, :2], x[:, :2]], axis=1), pad).T
    loaded = (N.sum(1) > 0.10 * mg) & (t >= s.delay)
    double = (N.min(axis=1) > 0.01 * mg) & loaded
    z["double_support"] = double
    z["support_margin"] = np.where(double, margins, 0.0)
    z["com_margin"] = np.where(double, com_margin, 0.0)
    # Independently recover the net pressure point from the measured
    # per-foot normal loads. Every loaded contact contributes its own moment.
    cop_error = norm(
        (N[:, :, None] * z["foot_cop"]).sum(1) / np.maximum(N.sum(1)[:, None], 1.0e-9) - cop
    )
    ratio = norm(F[:, :, :2]) / np.maximum(0.0001, N)
    # A fixed material point on the center of each sole, projected on world XY.
    # Its total motion under load includes pivoting around a heel or a toe.
    walk = norm(np.diff(feet[:, :, :2], axis=0))
    load = (N > 0.01 * mg) & (t[:, None] >= s.delay)
    drift = (walk * (load[:-1] & load[1:])).sum(0)
    demand = z["loads"].min(1) / np.maximum(1.0, z["loads"].sum(1))
    tau = z["tau"][:-1]
    work = tau * np.diff(q[:, 7:], axis=0)
    z["positive_work"] = np.r_[0.0, np.cumsum(np.maximum(work, 0.0).sum(1))]
    step = np.cumsum((F.sum(1) - [0.0, 0.0, mg])[:-1] * dt, axis=0)
    impulse_error = norm(step - mass * (v[1:] - v[0]))
    angular_error = norm(np.cumsum(z["moment"][:-1] * dt, axis=0) - H[1:] + H[0])
    bounds, _, speed = limits()
    if craft is None:
        m = audit("rx78", q[:, 7:], False)
    else:
        bounds, speed = vehicle.range, vehicle.speed
        m = craft.audit(q[:, 7:], False)
    yaw = s.yaw if isinstance(s, Jump) else 0.0
    goal = Rotation.from_euler("z", yaw, degrees=True)
    target = (goal.inv() * R).magnitude() / D2R
    steady = t > t[-1] - 0.5
    share = N[loaded, 0] / N[loaded].sum(1)
    out = dict(
        id=key,
        kind="transfer" if isinstance(s, Transfer) else "jump",
        settings=asdict(s),
        step_s=float(dt),
        total_s=float(t[-1]),
        fuel_kg=0.0,
        body=m,
        work_kJ=float(z["positive_work"][-1] / 1.0e3),
        negative_work_kJ=float(np.minimum(work, 0.0).sum() / 1.0e3),
        energy_change_J=float(z["energy"][-1] - z["energy"][0]),
        peak_power_kW=float(np.maximum(work, 0.0).sum(1).max() / (dt * 1.0e3)),
        torque_fraction=float(peak.max()),
        speed_fraction=float(np.max(abs(dq[:, 6:]) / (speed * speed_scale))),
        joint_margin_deg=float(min((q[:, 7:] - bounds[0]).min(), (bounds[1] - q[:, 7:]).min()) / D2R),
        peak_normal_kN=float(N.sum(1).max() * 0.001),
        peak_weight=float(N.sum(1).max() / mg),
        friction_peak=float(ratio[load].max()),
        foot_tilt_deg=float(np.arccos(np.clip(basis[:, :, 2, 2][load].min(), -1.0, 1.0)) / D2R),
        share_left=[float(share.min()), float(share.max())],
        foot_travel_loaded_m=drift.tolist(),
        lowest_m=float(z["lowest"].min()),
        cop_reconstruction_m=float(cop_error[loaded].max()),
        min_cop_margin_m=float(margins[double].min()),
        min_com_margin_m=float(com_margin[double].min()),
        min_target_share=float(demand[z["loads"].sum(1) > 0.10 * mg].min()),
        side_excursion_m=float(abs(x[:, 1]).max()),
        final_offset_m=x[-1, :2].tolist(),
        error_deg=float(target[-1]),
        hold_deg=float(target[steady].max()),
        final_speed_m_s=float(norm(v[-1])),
        hold_speed_m_s=float(norm(v[steady]).max()),
        hold_rate_deg_s=float(norm(dq[steady, 3:6]).max() / D2R),
        P_residual_Ns=float(impulse_error.max()),
        H_residual_Nms=float(angular_error.max()),
        yaw_end_deg=float(euler[-1, 0]),
        yaw_goal_deg=yaw,
    )
    passed = bool(
        m["passed"]
        and max(out["torque_fraction"], out["speed_fraction"]) < 1.0
        and out["joint_margin_deg"] > 0.0
        and out["hold_deg"] < 0.1
        and out["hold_speed_m_s"] < 0.005
        and out["hold_rate_deg_s"] < 0.1
        and out["friction_peak"] < s.mu + 1.0e-4
        and out["min_com_margin_m"] > 0.0
        and out["cop_reconstruction_m"] < 1.0e-8
        and out["min_cop_margin_m"] > -0.0001
        and out["lowest_m"] > -0.01
    )
    if isinstance(s, Jump):
        # Zero total contact force, allowing NO nonzero interruption.
        gaps = contiguous(N.sum(axis=1) <= 0.0)
        a, b = max(gaps, key=lambda ij: ij[1] - ij[0])
        times = t[a : b + 1] - t[a]
        ball = x[a] + times[:, None] * v[a] - 0.5 * (times * times)[:, None] * [0.0, 0.0, s.g]
        rise = x[a : b + 1, 2] - x[a, 2]
        rel = H[a : b + 1] - H[a]
        interior = (t >= s.launch + s.delay_air) & (t <= s.land - s.delay_air)
        substep = norm(H[interior] - H[interior][0])
        top = a + int(np.argmax(rise))
        active_turn = float(euler[b, 0] - euler[a, 0])
        out.update(
            takeoff_s=float(t[a]),
            touchdown_s=float(t[b]),
            air_s=float(t[b] - t[a]),
            apex_s=float(t[top]),
            apex_m=float(x[top, 2]),
            rise_m=float(rise.max()),
            takeoff_velocity_m_s=v[a].tolist(),
            touchdown_velocity_m_s=v[b].tolist(),
            takeoff_H_Nms=H[a].tolist(),
            air_H_drift_Nms=float(norm(rel).max()),
            air_Hz_drift_Nms=float(abs(rel[:, 2]).max()),
            stroke_H_drift_Nms=float(substep.max()),
            ballistic_error_m=float(norm(x[a : b + 1] - ball).max()),
            all_free_s=float(sum(j - i for i, j in gaps) * dt),
            clearance_at_apex_m=float(z["lowest"][top].min()),
            min_stroke_clearance_m=float(z["lowest"][interior].min()),
            turn_in_air_deg=active_turn,
            yaw_touchdown_deg=float(euler[b, 0]),
            turn_ground_deg=float(euler[-1, 0] - active_turn),
            peak_landing_kN=float(N[b:].sum(1).max() / 1.0e3),
            peak_takeoff_kN=float(N[:a].sum(1).max() / 1.0e3),
            air_work_kJ=float((z["positive_work"][b] - z["positive_work"][a]) / 1.0e3),
            stroke_deg=(z["coeff"] / D2R).tolist(),
        )
        passed &= bool(
            t[a] < s.launch + s.delay_air
            and t[b] > s.land - s.delay_air
            and out["min_stroke_clearance_m"] > 0.0
            and out["ballistic_error_m"] < 0.005
            and abs(active_turn - yaw) < 0.05
            and out["stroke_H_drift_Nms"] < 0.01
            and out["air_Hz_drift_Nms"] < 0.05
        )
    else:
        out.update(
            min_normal_ratio=float(N[t > s.delay].sum(1).min() / mg),
            peak_load_s=float(t[loaded][share.argmax()]),
            low_load_s=float(t[loaded][share.argmin()]),
        )
        passed &= bool(np.all(double[t > s.delay]) and min(share.max(), 1.0 - share.min()) > 0.80)
    out["passed"] = passed
    return out


def job(args):
    key, dt = args
    s = CASES[key]
    z, peak = run(s, dt)
    row = summary(key, s, z, peak)
    if dt == BASE_STEP:
        np.savez_compressed(FOLDER / (key + ".npz"), **z)
        (FOLDER / (key + ".xml")).write_text(xml(s.g, s.mu, dt))
    print(
        key,
        dt,
        row["passed"],
        "torque",
        round(row["torque_fraction"], 3),
        "end",
        round(row["hold_deg"], 4),
        "speed",
        round(row["hold_speed_m_s"], 5),
        "COP",
        round(row["min_cop_margin_m"], 3),
        "arc",
        round(row.get("ballistic_error_m", 0), 6),
        "H",
        round(row.get("stroke_H_drift_Nms", 0.0), 5),
        round(row.get("air_Hz_drift_Nms", 0.0), 6),
        "turn",
        round(row.get("turn_in_air_deg", 0.0), 4),
        flush=True,
    )
    return row


def threshold(spec, seconds):
    from dataclasses import replace

    import mujoco as mj

    from .surface import LegCurve, transfer

    m = mj.MjModel.from_xml_string(xml(spec.g, spec.mu))
    curve = LegCurve(m)
    rows = []
    for stamp in seconds:
        R = replace(spec, swing=float(stamp))
        r = dict(swing_s=float(stamp), feasible=False)
        try:
            *_start, n, h = transfer(curve, R, np.arange(0.0, R.total, 0.01))
        except ValueError as e:
            r["reason"] = str(e)
        else:
            r.update(feasible=True, min_share=float((n.min(1) / n.sum(1)).min()))
        rows.append(r)
    return rows


def study(workers=8):
    FOLDER.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(job, [(k, j) for j in STEPS for k in CASES]))
    r = dict(
        cases={r["id"]: r for r in rows if r["step_s"] == BASE_STEP},
        half_step={r["id"]: r for r in rows if r["step_s"] == BASE_STEP / 2.0},
        transfer_timing=threshold(CASES["shift"], np.round(np.arange(3.0, 4.501, 0.1), 1)),
    )
    keys = [
        "id",
        "step_s",
        "total_s",
        "yaw_goal_deg",
        "air_s",
        "rise_m",
        "turn_in_air_deg",
        "yaw_end_deg",
        "hold_deg",
        "hold_rate_deg_s",
        "hold_speed_m_s",
        "work_kJ",
        "air_work_kJ",
        "peak_normal_kN",
        "peak_weight",
        "min_cop_margin_m",
        "min_com_margin_m",
        "torque_fraction",
        "speed_fraction",
        "P_residual_Ns",
        "H_residual_Nms",
        "passed",
    ]
    # Keep the peak contact loads as a convergence series. Force spikes
    # change more than net impulses, duration, or yaw with integration rate.
    r["step_sweep"] = {
        name: [
            {
                k: a.get(k)
                for k in [
                    *keys,
                    "peak_takeoff_kN",
                    "peak_landing_kN",
                    "ballistic_error_m",
                    "air_Hz_drift_Nms",
                    "stroke_H_drift_Nms",
                    "min_stroke_clearance_m",
                ]
            }
            for a in rows
            if a["id"] == name
        ]
        for name in CASES
    }
    write(FOLDER / "summary.json", r)
    table(FOLDER / "summary.csv", rows, keys)
    if not all(a["passed"] for a in rows):
        raise ArithmeticError(
            "Surface trials failed: " + str([a["id"] for a in rows if not a["passed"]])
        )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8)
    study(p.parse_args().workers)
