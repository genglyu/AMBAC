"""Jump height, airborne range and landing with the calibrated leg chains.

A two-dimensional linkage solves the ground-relative fore/aft coordinate,
the height and zero pitch momentum. The only bridge from this planner to
MuJoCo is through the hinge servos and the registered thruster sites.
"""

from dataclasses import dataclass, replace

import mujoco as mj
import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import BPoly, CubicSpline
from scipy.spatial.transform import Rotation

from .common import D2R, G0, ISP
from .condition import assemble
from .flight import norm
from .ms_gravity import model
from .ms_lift import actuate, set_at_pose
from .ms_walk import smooth
from .surface import MOON, Jump, LegCurve, linkage, run
from .surface_study import contiguous


@dataclass(frozen=True)
class Leap(Jump):
    slope: float = 0.0
    flight_time: float = 0.0
    fraction: float = 0.0
    warmup: float = 0.04
    vertical: float = 0.0
    feedback: bool = True

    @property
    def airtime(self):
        return self.flight_time or 2.0 * self.v / self.g

    @property
    def onset(self):
        return self.extend + 0.04


class Target:
    def __init__(self, key, s):
        self.key = key
        k, src = model(key)
        self.craft = assemble(k)
        self.src = src
        curve = LegCurve(mj.MjModel.from_xml_string(src), measured=True)
        self.rig = None
        self.a = 0.0
        self.trim = 0.0
        self.lead = 0.0
        self.updates = 0
        self.relaxed = 0
        if s.fraction or s.vertical:
            z = self.motion(curve, s, np.array([s.launch + 0.5 * s.airtime]))[0][0][0]
            world = Rotation.from_euler("y", z[0]).inv()
            task, acc, u = set_at_pose(key, z[1:], world.apply([0.0, 0.0, 1.0]))
            self.rig = task.r
            if s.vertical:
                s = replace(s, fraction=s.vertical / acc)
            if not (0 < s.fraction <= 1.0):
                raise ValueError(f"Throttle fraction {s.fraction} at {acc}")
            self.a = acc * s.fraction
            self.trim = acc
            self.levels = u * s.fraction
            self.lead = task.max_delay
            self.allow = task.gate()
            self.attitude = world.inv()
            self.joints = z[1:].copy()
            # A symmetric burn has zero time-weighted impulse about the apex.
            # Its two smooth ramps together consume one ramp's worth of time.
            gap = 2 * s.onset + s.warmup
            if self.a >= s.g or s.airtime < gap + s.warmup:
                raise ValueError("No finite return with this burn")
            s = replace(s, flight_time=(2 * s.v - self.a * gap) / (s.g - self.a))
        self.s = s

    def motion(self, c, s, t):
        q, h, v, acc = linkage(c, s, t)
        self.pressure = np.zeros_like(t)
        self.horizontal = np.zeros((len(t), 3))
        self.requested_velocity = 0.0
        if not s.slope:
            return q, h, v, acc
        # Acceleration is proportional to the ground normal only during
        # push-off. The reflected law brakes the same impulse after landing.
        start = s.launch - s.drive
        g = np.linspace(start, s.launch, 161)
        push = linkage(c, s, g)[3] + s.g
        ax = CubicSpline(g, s.slope * push * smooth((g - start) / (0.16 * s.drive)))
        vx = ax.antiderivative()
        px = vx.antiderivative()
        u0 = float(vx(g[-1]))
        self.requested_velocity = u0
        delta = float(px(g[-1]))
        # Shift back a little during the squat to centre the launch. The leg
        # follows through after release, then returns above the landing site.
        a = BPoly.from_derivatives([s.delay, start], [[0.0, 0.0, 0.0], [-delta, 0.0, 0.0]])
        b = BPoly.from_derivatives([s.launch, s.launch + s.extend], [[0.0, u0, 0.0], [0.0, 0.0, 0.0]])

        def horizontal(time):
            time = np.asarray(time)
            clock = np.minimum(time, s.launch + s.land - time)
            j = clock >= start
            k = clock >= s.launch
            p = np.clip(clock, start, s.launch)
            r = np.clip(clock, s.delay, start)
            z = np.clip(clock, s.launch, s.launch + s.extend)
            out = np.stack(
                [
                    np.where(k, b(z, i), np.where(j, fn(p) - (delta if not i else 0.0), a(r, i)))
                    for i, fn in enumerate((px, vx, ax))
                ],
                axis=-1,
            )
            side = np.sign((s.land + s.launch) / 2 - time)
            out[..., 0] *= side
            out[..., 2] *= side
            return out

        self.horizontal = hor = horizontal(t)
        stance = (t < s.launch) | (t >= s.land)
        self.pressure = hor[:, 0] - h * hor[:, 2] / np.maximum(0.00001, s.g + acc)
        self.pressure[~stance] = 0.0
        if abs(self.pressure).max() > c.pad[0] - 0.01:
            raise ValueError(
                f"Nominal pressure outside sole {self.pressure.min():.3f} {self.pressure.max():.3f}"
            )
        # C² interpolation of both prescribed COM coordinates. The third
        # equation is conservation of pitch momentum about the system COM.
        knots = [
            0.0,
            s.delay,
            start,
            s.launch,
            s.launch + s.extend,
            s.land - s.extend,
            s.land,
            s.land + s.drive,
            s.total - s.rest,
            s.total,
        ]
        xs = np.unique(
            np.concatenate(
                [
                    np.linspace(a, b, max(16, round((b - a) * 520)))
                    for a, b in zip(knots[:-1], knots[1:], strict=True)
                ]
            )
        )
        (_, _, _), hh, dh, ddh = linkage(c, s, xs)
        x = horizontal(xs)
        speed = CubicSpline(xs, np.column_stack((x[:, 1], dh)))

        def ode(time, y):
            if np.max(np.abs(speed(time))) < 1.0e-12:
                return np.zeros(3)
            _, J = c.at(y, sagittal=True)
            return np.linalg.solve(J, np.r_[speed(time), 0.0])

        y0 = c.curve(hh[0])
        sol = solve_ivp(
            ode,
            [0.0, s.total],
            y0,
            t_eval=xs,
            rtol=1e-9,
            atol=1e-11,
            method="DOP853",
            first_step=0.01,
            max_step=min(0.045, s.extend * 0.19),
        )
        if not sol.success:
            raise ArithmeticError("Sagittal linkage failed")
        chart = CubicSpline(xs, sol.y.T, bc_type="clamped")
        p, dp, ddp = [chart(t, i) @ c.S.T for i in range(3)]
        p += c.base
        return (p, dp, ddp), h, v, acc

    def throttle(self, t, s):
        time = np.minimum(t - s.launch, s.land - t)
        return smooth((time - s.onset) / s.warmup)

    def setup(self, z, c, s):
        if self.rig is None:
            return
        r = self.rig
        t = z["t"]
        ramp = self.throttle(t, s)
        z["throttle"] = ramp
        z["u"] = ramp[:, None] * self.levels
        z["ids"] = r.steering.ids
        z["axes"] = r.steering_axes.copy()
        z["names"] = np.asarray(r.names)
        z["thrust"] = np.zeros((len(t), 3))
        z["thrust_moment"] = np.zeros((len(t), 3))
        dt = t[1]
        v = np.r_[0.0, np.cumsum(ramp[:-1]) * dt * self.a]
        self.vz = v + s.v - (t - s.launch) * s.g
        self.hz = (
            np.r_[0.0, np.cumsum(0.5 * (v[:-1] + v[1:])) * dt]
            + c.height(s.toe_knee)
            + s.v * (t - s.launch)
            - 0.5 * s.g * (t - s.launch) ** 2
        )
        self.period = round(0.04 / dt)
        self.cmd = self.levels
        self.next = 0
        np.testing.assert_allclose(z["q_cmd"][ramp > 0] - self.joints, 0.0, atol=5.0e-6)

    def apply(self, z, m, d, i):
        if self.rig is None:
            return
        if z["throttle"][i] > 0.0:
            if self.s.feedback and i >= self.next:
                self.next = i + self.period
                r = self.rig
                self.updates += 1
                q = Rotation.from_quat(d.qpos[3:7], scalar_first=True)
                accel = 6.0 * (q.inv() * self.attitude).as_rotvec() - 5.0 * d.qvel[3:6]
                delta = np.array([self.requested_velocity, 0.0, self.vz[i]]) - d.subtree_linvel[1]
                trans = 2.0 * delta
                trans[2] += 1.5 * (self.hz[i] - d.subtree_com[1, 2])
                for gain in [1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125, 0.0]:
                    if not gain:
                        self.cmd = self.levels
                        break
                    desired = q.inv().apply(np.array([0.0, 0.0, self.a]) + trans)
                    acc = self.attitude.inv().apply([0.0, 0.0, self.a])
                    point = r.at(self.joints, alpha=gain * accel, accel=acc + gain * (desired - acc))
                    try:
                        self.cmd = r.allocate(point, permitted=self.allow)[0]
                        break
                    except ValueError:
                        continue
                self.relaxed += int(gain < 1.0)
            z["u"][i] = self.cmd * z["throttle"][i]
            z["thrust"][i], z["thrust_moment"][i] = actuate(self.rig, m, d, z["u"][i])
        else:
            d.qfrc_applied.fill(0.0)


def verify(controller, z, peak, dt, speed_scale):
    s = controller.s
    t = z["t"]
    c = controller.craft
    r = c.vehicle("native")
    mass = r.mass
    F = z["force_l"] + z["force_r"]
    N = F[:, 2]
    begin, end = max(contiguous(N <= 0.0), key=lambda p: p[1] - p[0])
    a = slice(begin, end + 1)
    pose = z["qpos"]
    q = pose[:, 7:]
    v = z["velocity"]
    x = z["com"]
    R = Rotation.from_quat(pose[:, 3:7], scalar_first=True)
    angles = R.as_euler("ZYX", degrees=True)
    pitch = angles[:, 1]
    thrust = z.get("thrust", np.zeros_like(F))
    torques = z.get("thrust_moment", np.zeros_like(F))
    firing = norm(thrust) > 1.0
    fuel = (z["u"][:-1].sum() * dt / (G0 * ISP)) if "u" in z else 0.0
    cap = r.speed * speed_scale
    rate = (abs(z["qvel"][:, 6:]) / cap).max(axis=0)
    margin = min((q - r.range[0]).min(), (r.range[1] - q).min()) / D2R
    work = np.maximum(z["tau"][:-1] * np.diff(q, axis=0), 0.0).sum(1)
    hold = t > t[-1] - 0.5
    speed = norm(v[hold]).max()
    spin = norm(z["qvel"][hold, 3:6]).max() / D2R
    error = R[hold].magnitude().max() / D2R
    dy = norm(z["feet"][end:, :].reshape(-1, 2, 3)[:, :, :2] - z["feet"][end, :].reshape(2, 3)[:, :2])
    foot = z["feet"].reshape(-1, 2, 3)
    landing = 0.5 * (foot[end:, :, :2] - foot[begin, :, :2]).sum(1)
    body = c.audit(q, False)
    expected = (F + thrust - [0.0, 0.0, mass * s.g])[:-1].cumsum(0) * dt
    P = norm(expected - mass * (v[1:] - v[0])).max()
    H = norm((z["moment"] + torques)[:-1].cumsum(0) * dt - z["H"][1:] + z["H"][0]).max()
    entry = v[begin]
    flight = t[a] - t[begin]
    imp = np.cumsum(thrust[a], axis=0) * dt / mass
    powered = np.vstack(
        [np.zeros(3), np.cumsum(imp[:-1] - 0.5 * thrust[begin:end] * dt / mass, axis=0) * dt]
    )
    ballistic = x[begin] + np.outer(flight, entry) - 0.5 * np.outer(flight**2, [0, 0, s.g])
    track = norm(x[a] - ballistic - powered).max()
    gap = z["lowest"][firing].min() if np.any(firing) else None
    ready = (float(v[begin, 0]), float(v[begin, 2]))
    return dict(
        vehicle=controller.key,
        gravity=s.g,
        dt_s=dt,
        threshold=s.slope,
        throttle=s.fraction,
        trim_m_s2=controller.trim,
        jet_m_s2=controller.a,
        requested_vx=controller.requested_velocity,
        vx=ready[0],
        vz=ready[1],
        time=t[-1],
        air=t[end] - t[begin],
        rise=x[a, 2].max() - x[begin, 2],
        apex_over_start_m=x[a, 2].max() - x[0, 2],
        takeoff=t[begin],
        touchdown=t[end],
        range_m=x[end, 0] - x[begin, 0],
        foot_range_m=landing[0, 0],
        pitch_end=pitch[-1],
        pitch0=pitch[0],
        pitch_launch=pitch[begin],
        hold_angle=error,
        hold_speed=speed,
        hold_spin=spin,
        landing_drift_m=dy.max(),
        yaw_end=angles[-1, 0],
        power_kW=work.max() * 0.001 / dt,
        work_kJ=work.sum() * 0.001,
        demand=peak.max(),
        rate=rate.max(),
        margin=margin,
        limiter=r.m.joint(int(peak.argmax()) + 1).name,
        body=body["passed"],
        fuel_kg=fuel,
        jet_gap=gap,
        kick_kN=N[:begin].max() * 0.001,
        landing_kN=N[end:].max() * 0.001,
        P_error=P,
        H_error=H,
        trajectory_error=track,
        updates=controller.updates,
        relaxed=controller.relaxed,
        max_planned_cop_m=abs(controller.pressure).max(),
    )


def trial(key, s, dt=0.0005, scale=4.0, sv=2.5):
    a = Target(key, s)
    z, peak = run(a.s, dt, source=a.src, guidance=a, motor_scale=scale * scale, servo_rate=sv)
    return verify(a, z, peak, dt, scale), z


def scenario(key, name):
    from .ms_boost import retime

    earth = name.startswith("earth")
    dat = {
        "earth_free": (7.0, 0.20, 0.0),
        "earth_power": (7.0, 0.20, 1.60),
        "earth_up": (7.0, 0.0, 1.6),
        "earth_limit": (9.6, 0.20, 1.6),
        "moon_free": (5.2, 0.20, 0.0),
        "moon_half": (5.2, 0.20, 0.80),
        "moon_long": (5.2, 0.20, 1.23),
        "moon_sprint": (7.0, 0.20, 1.0),
        "moon_up": (5.2, 0.0, 1.23),
        "moon_overrun": (7.0, 0.20, 0.0),
    }
    v, slope, boost = dat[name]
    g = G0 if earth else MOON
    base = retime(Leap())
    k = base.v / v
    s = replace(
        base,
        g=g,
        slope=slope,
        vertical=boost,
        v=v,
        drive=base.drive * k,
        extend=base.extend * k,
        delay_air=0.08 * k,
        dip=base.dip * np.sqrt(G0 / g),
        delay=0.3,
        rest=3.0,
        support_vel=base.support_vel * np.sqrt(G0 / g),
        support_momentum=base.support_momentum * np.sqrt(g / G0),
    )
    return Target(key, s), 6.0 if name == "earth_limit" else 4.0, 2.46 if earth else 1.7


def inspect_plume(a, z):
    """Sample open valves at least once per 10 ms during the burn and
    recheck every command transition against the registered exterior."""
    from .ms_aperture import replay
    from .ms_comparison import ASSETS
    from .ms_trim_mesh import mesh

    r = a.rig
    if r is None:
        return True, 0
    n = max(1, int(0.01 / z["t"][1]))
    changes = np.flatnonzero(np.any(np.diff(z["u"], axis=0) != 0, axis=1)) + 1
    ids = np.unique(np.r_[np.arange(0, len(z["t"]), n), changes, changes - 1])
    ids = ids[z["throttle"][ids] > 0]
    data = {k: z[k][ids] for k in ("t", "qpos", "u")}
    data["gimbal"] = np.tile(r.steering_axes, (len(ids), 1, 1))
    lip = r.steering.sites(r.steering_axes)
    data["lip"] = np.tile(lip, (len(ids), 1, 1))
    result = replay(a.craft.plant, mesh(ASSETS, a.key), data, r.steering.ids)
    return result["measured_clear"] and result["supplement_clear"], len(ids)


def experiment(arg):
    from dataclasses import asdict

    key, name, dt, out = arg
    a, scale, sv = scenario(key, name)
    z, peak = run(a.s, dt, source=a.src, guidance=a, motor_scale=scale**2, servo_rate=sv)
    row = verify(a, z, peak, dt, scale)
    plume, n = inspect_plume(a, z)
    if a.rig is not None:
        z["lip"] = a.rig.steering.sites(a.rig.steering_axes)
    info = {
        k: z[k]
        for k in (
            "qpos",
            "qvel",
            "velocity",
            "com",
            "t",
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
        if k in z
    }
    # "Stable" here concerns balance, not the precision of a pointing manoeuvre.
    passed = bool(
        row["body"]
        and plume
        and row["demand"] < 1
        and row["rate"] < 1
        and row["margin"] > 0
        and row["hold_speed"] < 0.01
        and row["hold_spin"] < 0.10
        and row["hold_angle"] < 1.5
        and row["landing_drift_m"] < 0.10
        and row["trajectory_error"] < 0.012
        and (row["jet_gap"] is None or row["jet_gap"] > 0.25)
    )
    row.update(
        case=name,
        settings=asdict(a.s),
        passed=passed,
        speed_x=scale,
        torque_x=scale**2,
        servo_rate=sv,
        plume=plume,
        checked=n,
        lead_s=a.lead,
    )
    if dt == 0.00025:
        np.savez_compressed(out / f"{key}_{name}.npz", **info)
    print(
        key,
        name,
        dt,
        passed,
        plume,
        *[
            round(float(row[x]), 4)
            for x in (
                "rise",
                "range_m",
                "demand",
                "rate",
                "hold_angle",
                "hold_speed",
                "hold_spin",
                "landing_drift_m",
                "fuel_kg",
                "trajectory_error",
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
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--out", type=Path, default=Path("results/film/lift"))
    args = p.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    jobs = [
        (k, name, dt, args.out)
        for dt in (0.00025, 0.000125)
        for name in (
            "earth_free",
            "earth_power",
            "earth_up",
            "earth_limit",
            "moon_free",
            "moon_half",
            "moon_long",
            "moon_sprint",
            "moon_up",
            "moon_overrun",
        )
        for k in BIPEDS
    ]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(experiment, jobs))
    save_csv(args.out / "jump.csv", [{k: v for k, v in r.items() if k != "settings"} for r in rows])
    (args.out / "jump.json").write_text(json.dumps(rows, allow_nan=False, indent=2) + "\n")


if __name__ == "__main__":
    main()
