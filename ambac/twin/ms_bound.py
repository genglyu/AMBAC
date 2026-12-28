"""Reverse design of an assisted high jump from the final running plant.

The first sample is the arrival of two level feet at the floor with a
prescribed approach velocity. The prior running gait is not generated.
The free base is never re-positioned or re-started at any phase boundary.
"""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import BPoly, CubicSpline

from .common import D2R, G0
from .ms_leap import Leap, Target, inspect_plume, verify
from .ms_lift import actuate
from .ms_walk import smooth
from .surface import run


@dataclass(frozen=True)
class Bound(Leap):
    g: float = G0
    approach: float = 6.0
    down: float = 2.0
    plant: float = 0.055
    drive: float = 0.087
    v: float = 25.0
    deep_knee: float = 94.5
    toe_knee: float = 65.0
    extend: float = 0.027
    reach: float = 0.135
    strike: float = -0.275
    release: float = 0.25
    vertical: float = 1.75
    prep: float = 0.7
    dip: float = 2.22
    rest: float = 1.8
    support_vel: float = 1.63
    support_momentum: float = 12.29
    delay_air: float = 0.15

    @property
    def launch(self):
        return self.plant + self.drive

    @property
    def onset(self):
        return self.reach + 0.01

    @property
    def total(self):
        return self.land + self.drive + self.dip + self.rest


def path(c, s):
    """COM over the support region. In flight these functions describe
    the position *relative to the moving soles*. The COM travels freely.
    """
    ta, tb = s.launch, s.land
    h0, h1, h2 = c.height([s.start_knee, s.deep_knee, s.toe_knee])
    h3 = h2 + 0.48 * s.extend * s.v
    h4 = h1 + 0.5 * s.plant * s.down
    knots = [
        0.0,
        s.plant,
        ta,
        ta + s.extend,
        tb - s.extend,
        tb,
        tb + s.drive,
        tb + s.drive + s.dip,
        s.total,
    ]
    height = BPoly.from_derivatives(
        knots,
        [
            [h4, -s.down, 0.0],
            [h1, 0.0, 0.0],
            [h2, s.v, -s.g],
            [h3, 0.0, 0.0],
            [h3, 0.0, 0.0],
            [h2, -s.v, -s.g],
            [h1, 0.0, 0.0],
            [h0, 0.0, 0.0],
            [h0, 0.0, 0.0],
        ],
    )
    # Braking is distributed in proportion to the landing reaction, so the
    # centre of pressure stays in the foot polygon even at first contact.
    land = np.linspace(tb, tb + s.drive, 241)
    n = height(land, 2) + s.g
    weight = CubicSpline(land, n * smooth((tb + s.drive - land) / (0.11 * s.drive)))
    brake = CubicSpline(land, -s.approach * weight(land) / weight.integrate(land[0], land[-1]))
    velocity = brake.antiderivative()
    pos = velocity.antiderivative()
    dx = s.approach * s.drive + pos(land[-1])
    x0 = s.release - ta * s.approach
    end = tb + s.drive
    knotsx = [0.0, ta, ta + s.reach, tb - s.reach, tb, end, end + s.dip, s.total]
    horizontal = BPoly.from_derivatives(
        knotsx,
        [
            [x0, s.approach, 0.0],
            [s.release, s.approach, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [s.strike, s.approach, 0.0],
            [s.strike + dx, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        ],
    )

    def evaluate(t):
        ht = np.array([height(t, i) for i in range(3)]).T
        x = np.array([horizontal(t, i) for i in range(3)]).T
        j = (t >= tb) & (t <= end)
        u = t[j]
        x[j] = np.array(
            [s.strike + s.approach * (u - tb) + pos(u), s.approach + velocity(u), brake(u)]
        ).T
        return x, ht

    return np.unique(knots + knotsx), evaluate


def trace(c, s):
    anchors, coords = path(c, s)
    ts = np.unique(
        np.concatenate(
            [
                np.linspace(a, b, max(44, round((b - a) * 850)))
                for a, b in zip(anchors[:-1], anchors[1:], strict=True)
            ]
        )
    )
    X, H = coords(ts)
    f = CubicSpline(ts, np.column_stack([X[:, 1], H[:, 1]]))

    def rate(t, y):
        vel = f(t)
        if np.max(abs(vel)) < 1.0e-11:
            return np.zeros(3)
        _, mat = c.at(y, sagittal=True)
        return np.linalg.solve(mat, np.r_[vel, 0.0])

    state = solve_ivp(
        rate,
        [s.total, 0.0],
        c.curve(H[-1, 0]),
        t_eval=ts[::-1],
        rtol=2.0e-10,
        atol=1.0e-12,
        method="DOP853",
        first_step=0.006,
        max_step=0.0045,
    )
    if not state.success:
        raise ArithmeticError("Cannot close leg linkage")
    y = state.y.T[::-1]
    chart = CubicSpline(ts, y, bc_type=((1, rate(0.0, y[0])), (1, np.zeros(3))))
    return coords, chart


class Plant(Target):
    def motion(self, c, s, t):
        coords, curve = trace(c, s)
        x, h = coords(t)
        self.horizontal = x
        self.requested_velocity = s.approach
        self.pressure = x[:, 0] - x[:, 2] * h[:, 0] / np.maximum(s.g + h[:, 2], 1.0e-6)
        self.pressure[(t >= s.launch) & (t < s.land)] = 0.0
        if abs(self.pressure).max() > c.pad[0] - 0.003:
            raise ValueError(
                f"CoP {self.pressure.min():.3f} {self.pressure.max():.3f} vs pad {c.pad[0]}"
            )
        p, dp, ddp = [curve(t, i) @ c.S.T for i in range(3)]
        p += c.base
        return (p, dp, ddp), h[:, 0], h[:, 1], h[:, 2]

    def initial_velocity(self, m, d, c, dx):
        d.qvel[4] = dx[0]
        d.qvel[6:] = dx[1:]
        mj.mj_forward(m, d)
        jac = np.zeros((3, m.nv))
        k = c.body[0]
        mj.mj_jac(m, d, jac, None, d.xpos[k], k)
        d.qvel[:3] = -jac @ d.qvel
        mj.mj_forward(m, d)
        mj.mj_subtreeVel(m, d)
        np.testing.assert_allclose(
            d.subtree_linvel[1], [self.s.approach, 0.0, -self.s.down], atol=1.0e-5
        )
        for k in c.body:
            mj.mj_jac(m, d, jac, None, d.xpos[k], k)
            np.testing.assert_allclose(jac @ d.qvel, 0.0, atol=1.0e-4)

    def setup(self, z, c, s):
        super().setup(z, c, s)
        if self.rig is None or not s.prep:
            return
        self.ignition = np.where(self.rig.main, self.rig.caps * s.prep, 0.0)
        t = (z["t"] - s.plant) / s.drive
        z["support_jet"] = smooth(t / 0.2) * smooth((0.95 - t) / 0.22)
        self.shift_log = []

    def apply(self, z, m, d, i):
        if "support_jet" in z and z["support_jet"][i]:
            z["u"][i] = self.ignition * z["support_jet"][i]
            z["thrust"][i], z["thrust_moment"][i] = actuate(self.rig, m, d, z["u"][i])
        else:
            super().apply(z, m, d, i)

    def residual_pressure(self, z, i, mass):
        j = z["thrust"][i]
        moment = z["thrust_moment"][i]
        x, _, ax = self.horizontal[i]
        f = z["normal_cmd"][i] - j[2]
        p = (
            np.array([x, 0.0])
            + (np.array([moment[1], -moment[0]]) - z["h"][i] * (np.array([ax * mass, 0.0]) - j[:2])) / f
        )
        self.shift_log.append(p)
        return p - [self.pressure[i], 0.0]


# Illustrative pulse ratings after the pilot study. Both machines are assigned
# the same set. It is intentionally much stronger than the walking package.
TORQUE_NM = np.array([14.0, 7.0, 4.0, 9.0] * 2 + [42.0, 5.0, 5.0, 48.0, 5.0, 45.0] * 2) * 1.0e6
RATES = (
    np.array([190.0, 190.0, 230.0, 220.0] * 2 + [1500.0, 170.0, 190.0, 1300.0, 200.0, 350.0] * 2) * D2R
)


def barrier(plant, z, width=1.0, height=36.0):
    """Conservative test using every transformed contact box at each tick.
    Place the wall at the nominal mid-flight distance, before looking at the
    result. Inflate its thickness by a time-step allowance at both ends.
    """
    m = mj.MjModel.from_xml_string(plant.src)
    d = mj.MjData(m)
    s = plant.s
    x = s.approach * (s.launch + 0.5 * s.airtime)
    if not np.all(m.geom_type == mj.mjtGeom.mjGEOM_BOX):
        raise ValueError("Unsupported contact primitive")
    lowest = np.full(m.ngeom, np.inf)
    ts = np.zeros(m.ngeom)
    dt = z["t"][1]
    overshoot = 200.0 * dt
    for i, q in enumerate(z["qpos"]):
        d.qpos[:] = q
        mj.mj_fwdPosition(m, d)
        ext = (abs(d.geom_xmat.reshape(-1, 3, 3)) @ m.geom_size[..., None])[..., 0]
        overlap = abs(d.geom_xpos[:, 0] - x) <= ext[:, 0] + width * 0.5 + overshoot
        floor = d.geom_xpos[:, 2] - ext[:, 2]
        better = overlap & (floor < lowest)
        lowest[better] = floor[better]
        ts[better] = z["t"][i]
    first = int(lowest.argmin())
    if not np.isfinite(lowest[first]):
        raise ValueError("Never crossed target wall")
    return dict(
        wall_x_m=x,
        wall_width_m=width,
        wall_top_m=height,
        padding_m=overshoot,
        worst_box=m.geom(first).name,
        nearest_s=ts[first],
        wall_margin_m=lowest[first] - height - overshoot,
        apex_sole_m=z["lowest"].min(1).max(),
    )


def report(a, z, peak, dt, servo, contact):
    from .ms_propulsion import Engine, nozzle_groups

    s = a.s
    r = a.craft.vehicle("native")
    row = verify(a, z, peak, dt, RATES / r.speed)
    plume, n = inspect_plume(a, z)
    row.update(barrier(a, z))
    g = z["t"] < row["takeoff"]
    # End of each phase excludes the last sample (zero-duration).
    force = z["force_l"] + z["force_r"]
    net = (force + z["thrust"]) / r.mass
    air = (~g) & (z["t"] < row["touchdown"])
    thrust = z["thrust"]
    j = z["u"][:-1].sum(0) * dt
    eye = a.rig
    totals = [float(j[mask].sum()) for mask in (eye.main, eye.leg, eye.aux)]
    if not np.isclose(sum(totals), j.sum()):
        raise ValueError("Unaccounted impulse")
    angles = z["qpos"][:, 7:]
    watts = z["tau"] * z["qvel"][:, 6:]
    rates = np.max(np.abs(z["qvel"][:, 6:]), axis=0)
    names = [r.m.joint(i + 1).name for i in range(20)]
    graded = [
        dict(
            axis=name,
            peak_Nm=hi * limit,
            reference_Nm=reference,
            limit_Nm=limit,
            rated_deg_s=rate / D2R,
            peak_deg_s=v / D2R,
            utilization=hi,
            peak_speed_fraction=v / rate,
            positive_work_MJ=np.maximum(z["tau"][:-1, i] * np.diff(angles[:, i]), 0.0).sum() * 1.0e-6,
        )
        for i, (name, hi, reference, limit, rate, v) in enumerate(
            zip(names, peak, r.effort, TORQUE_NM, RATES, rates, strict=True)
        )
    ]
    old = row.pop("fuel_kg")
    foot_motion = z["feet"][g].reshape(-1, 2, 3)
    row.update(
        **dict(main_Ns=totals[0], foot_Ns=totals[1], other_Ns=totals[2]),
        impulse_Ns=j.sum(),
        fuel_kg=Engine().kilograms(j.sum()),
        legacy_kg=old,
        isp=Engine().isp_s,
        auxiliary900_kg=nozzle_groups(*totals),
        peak_nozzle_N=z["u"].sum(1).max(),
        plume=plume,
        plume_checks=n,
        approach_m_s=z["velocity"][0, 0],
        approach_vz=z["velocity"][0, 2],
        plant_drift_m=np.linalg.norm(foot_motion[:, :, :2] - foot_motion[0, :, :2], axis=-1).max(),
        max_abs_y_m=abs(z["com"][:, 1]).max(),
        takeoff_reaction_g=force[g, 2].max() / (r.mass * G0),
        landing_reaction_g=force[z["t"] >= row["touchdown"], 2].max() / (r.mass * G0),
        peak_support_g=np.linalg.norm(net, axis=1).max() / G0,
        penetration_m=-z["lowest"].min(),
        floor_dvz_m_s=force[g, 2].sum() * dt / r.mass,
        jet_ground_dvz_m_s=thrust[g, 2].sum() * dt / r.mass,
        jet_air_dvz_m_s=thrust[air, 2].sum() * dt / r.mass,
        jet_total_dvz_m_s=thrust[:-1, 2].sum() * dt / r.mass,
        gravity_dvz_m_s=-s.g * row["takeoff"],
        takeoff_s=row["takeoff"],
        same_entry_coast_m=row["vz"] ** 2 / (2 * s.g),
        peak_sum_MW=np.maximum(watts, 0.0).sum(1).max() * 1.0e-6,
        negative_MJ=-np.minimum(z["tau"][:-1] * np.diff(angles, axis=0), 0.0).sum() * 1.0e-6,
        launch_MJ=np.maximum(z["tau"][:-1] * np.diff(angles, axis=0), 0.0)[g[:-1]].sum() * 1.0e-6,
        contact_rate=contact,
        servo=servo,
        lead_s=a.lead,
        prep=s.prep,
        baseline_torque_ratio=float(max(peak * TORQUE_NM / r.effort)),
        baseline_rate_ratio=float(max(rates / r.speed)),
        speed_limiter=names[int(np.argmax(rates / RATES))],
    )
    row["passed"] = bool(
        row["body"]
        and plume
        and row["wall_margin_m"] > 0
        and row["demand"] < 1
        and row["rate"] < 1
        and row["margin"] > 0
        and row["hold_speed"] < 0.01
        and row["hold_spin"] < 0.10
        and row["hold_angle"] < 1.5
        and max(row["landing_drift_m"], row["plant_drift_m"]) < 0.10
        and row["trajectory_error"] < 0.025
        and row["penetration_m"] < 0.01
        and row["peak_nozzle_N"] < a.rig.caps.sum() + 1.0e-4
    )
    return row, graded


def check(job):
    from dataclasses import asdict

    from .design_data import DATA

    key, case, s, dt, contact, out = job
    a = Plant(key, s)
    r = a.craft.vehicle("native")
    servo = 6.0
    z, peak = run(
        a.s,
        dt,
        source=a.src,
        guidance=a,
        motor_scale=TORQUE_NM / r.effort,
        servo_rate=servo,
        contact_rate=contact,
    )
    row, joints = report(a, z, peak, dt, servo, contact)
    if row["peak_nozzle_N"] > DATA[key]["thrust_kgf"] * G0 + 1.0e-5:
        raise ArithmeticError("Total supply exceeded")
    row.update(case=case, joints=joints, settings=asdict(a.s))
    if dt == 0.00010:
        z["lip"] = a.rig.steering.sites(a.rig.steering_axes)
        keep = (
            "qpos",
            "qvel",
            "velocity",
            "com",
            "t",
            "feet",
            "force_l",
            "force_r",
            "lowest",
            "u",
            "axes",
            "lip",
            "ids",
            "thrust",
            "thrust_moment",
            "tau",
            "names",
        )
        np.savez_compressed(out / f"{key}_{case}.npz", **{k: z[k] for k in keep})
    print(
        key,
        case,
        dt,
        row["passed"],
        *[
            f"{k}={row[k]:.5g}"
            for k in (
                "apex_sole_m",
                "wall_margin_m",
                "range_m",
                "hold_angle",
                "rate",
                "demand",
                "peak_sum_MW",
                "plant_drift_m",
                "landing_drift_m",
                "fuel_kg",
                "peak_support_g",
            )
        ],
        flush=True,
    )
    return row


def main():
    import argparse
    import json
    from concurrent.futures import ProcessPoolExecutor
    from pathlib import Path

    from ..experiment import save_csv
    from .ms_gravity import BIPEDS

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=6)
    p.add_argument("--out", type=Path, default=Path("results/film/bound"))
    args = p.parse_args()
    d = args.out
    d.mkdir(parents=True, exist_ok=True)
    cases = [
        ("running", Bound(), 6.0),
        ("delayed", Bound(prep=0.0), 6.0),
        ("softer", Bound(), 4.0),
        ("short", Bound(approach=5.0, strike=-0.19, drive=0.080, toe_knee=67.0), 6.0),
    ]
    jobs = [(k, name, s, dt, cr, d) for dt in (0.0001, 0.00005) for name, s, cr in cases for k in BIPEDS]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(check, jobs))
    save_csv(
        d / "clearance.csv",
        [{k: v for k, v in r.items() if k not in ("settings", "joints")} for r in rows],
    )
    save_csv(
        d / "motors.csv",
        [
            dict(vehicle=r["vehicle"], case=r["case"], step=r["dt_s"], **j)
            for r in rows
            for j in r["joints"]
        ],
    )
    (d / "clearance.json").write_text(json.dumps(rows, allow_nan=False, indent=2) + "\n")


if __name__ == "__main__":
    main()
