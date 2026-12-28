"""Stored work and aerial attitude changes in a crouch-assisted Earth jump.

A constant-attitude thrust allocation is used before and after a central,
valves-closed shape change. The ground controller never supplies a free
torque or a vertical constraint. Energy storage is an explicit mechanical
power ledger, not a force that gets added at the centre of mass.
"""

from dataclasses import dataclass, replace

import mujoco as mj
import numpy as np
from scipy.interpolate import BPoly
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation

from .common import D2R, G0
from .condition import assemble
from .ms_bound import RATES, TORQUE_NM, Plant
from .ms_gravity import model
from .ms_leap import Leap, inspect_plume, verify
from .ms_lift import set_at_pose
from .ms_walk import smooth
from .surface import LegCurve, fit_loop, run, stroke


@dataclass(frozen=True)
class Spring(Leap):
    g: float = G0
    delay: float = 0.32
    dip: float = 1.48
    hold: float = 1.0
    deep_knee: float = 99.0
    toe_knee: float = 64.0
    v: float = 25.15
    drive: float = 0.0
    extend: float = 0.026
    rest: float = 2.0
    prep: float = 0.7
    vertical: float = 1.75
    settle_thrust: float = 1.80
    arm_turn: float = 10.0
    free: float = 1.55
    support_vel: float = 1.63
    support_momentum: float = 12.29
    delay_air: float = 0.15
    touchdown_v: float = 25.0
    brake: float = 0.10
    timing: float = 2.0

    @property
    def plant(self):
        return self.delay + self.dip + self.hold

    @property
    def launch(self):
        return self.plant + self.drive

    @property
    def total(self):
        return self.land + self.brake + self.dip + self.rest

    @property
    def onset(self):
        return self.extend + 0.05


def ramp(time, duration, order=0):
    """Quintic throttle switching law and its two causal integrals."""
    if order == 0:
        return smooth(time / duration)
    x = np.clip(time / duration, 0.0, 1.0)
    z = np.maximum(0.0, time - duration)
    if order == 1:
        return duration * (2.5 * x**4 - 3.0 * x**5 + x**6) + z
    return duration**2 * (0.5 * x**5 - 0.5 * x**6 + x**7 / 7.0) + 0.5 * duration * z + 0.5 * z**2


def pulse(t, s, on, off, order=0):
    return ramp(t - on, s.warmup, order) - ramp(t - off + s.warmup, s.warmup, order)


def flight_profile(s):
    """A zero-thrust coast straddles the apex. Solve for the times at
    which nominal forward integration returns to the take-off height.
    """
    w = s.warmup
    apex = (s.v - s.vertical * (s.onset + 0.5 * (s.free + 2 * w))) / (s.g - s.vertical)
    close = apex - 0.5 * s.free
    restart = apex + 0.5 * s.free

    def displacement(T):
        return (
            s.v * T
            - 0.5 * s.g * T * T
            + s.vertical * pulse(T, s, s.onset, close, 2)
            + s.settle_thrust * pulse(T, s, restart, T - s.onset, 2)
        )

    if min(close - s.onset, apex - s.free) < 2 * w or not 0.0 <= s.settle_thrust < s.g:
        raise ValueError("Insufficient separation of powered segments")
    T = brentq(
        displacement, restart + s.onset + 2 * w, 3.0 * s.v / (s.g - max(s.vertical, s.settle_thrust))
    )
    speed = (
        s.g * T
        - s.v
        - s.vertical * (close - s.onset - w)
        - s.settle_thrust * (T - s.onset - restart - w)
    )
    return T, speed, close, restart


class Crouch(Plant):
    def __init__(self, key, s):
        self.key = key
        name, self.src = model(key)
        self.craft = assemble(name)
        self.updates = self.relaxed = 0
        c = LegCurve(mj.MjModel.from_xml_string(self.src), measured=True)
        lo, hi = c.height([s.deep_knee, s.toe_knee])
        T, v0, self.close, self.restart = flight_profile(s)
        self.s = s = replace(
            s,
            drive=s.timing * (hi - lo) / s.v,
            brake=s.timing * (hi - lo) / v0,
            flight_time=T,
            touchdown_v=v0,
        )
        h = hi + 0.48 * s.extend * s.v
        self.mid = c.evaluate(h)[0]
        self.attitude = Rotation.from_rotvec([0.0, self.mid[0], 0.0])
        self.launch_rotation = self.attitude
        self.aim = Rotation.from_rotvec([0.0, 0.0, s.arm_turn * D2R])
        self.joints = self.mid[1:]
        self.requested_velocity = 0.0
        axis = self.attitude.inv().apply([0.0, 0.0, 1.0])
        task, self.trim, u = set_at_pose(key, self.joints, axis)
        if not 0.0 < s.vertical <= self.trim or s.settle_thrust > self.trim:
            raise ValueError(f"Thrust capacity {self.trim}")
        self.rig = task.r
        self.lead = task.max_delay
        self.allow = task.gate()
        self.a = s.vertical
        self.levels = u * (self.a / self.trim)
        self.descend = False
        self.coeff = np.zeros((2, 20))
        if s.arm_turn:
            grid = np.linspace(0.0, 1.0, 401)
            static = np.broadcast_to(self.mid, (len(grid), 21))
            self.coeff = fit_loop(
                c.m,
                static,
                np.zeros_like(static),
                stroke(grid),
                stroke(grid, 1),
                s.amplitude,
                s.arm_turn,
            )

    def motion(self, c, s, t):
        h0, h1, h2 = c.height([s.start_knee, s.deep_knee, s.toe_knee])
        h3 = h2 + 0.48 * s.extend * s.v
        keyframes = [(0.0, h0, 0.0, 0.0), (s.delay, h0, 0.0, 0.0), (s.delay + s.dip, h1, 0.0, 0.0)]
        if s.hold > 0:
            keyframes.append((s.plant, h1, 0.0, 0.0))
        keyframes.extend(
            [
                (s.launch, h2, s.v, -s.g),
                (s.launch + s.extend, h3, 0.0, 0.0),
                (s.land - s.extend, h3, 0.0, 0.0),
                (s.land, h2, -s.touchdown_v, -s.g),
                (s.land + s.brake, h1, 0.0, 0.0),
                (s.land + s.brake + s.dip, h0, 0.0, 0.0),
                (s.total, h0, 0.0, 0.0),
            ]
        )
        nodes = np.asarray(keyframes)
        p = BPoly.from_derivatives(nodes[:, 0], nodes[:, 1:])
        h, v, a = [p(np.clip(t, 0.0, s.total), i) for i in range(3)]
        pose = c.evaluate(h, v, a)
        if s.arm_turn:
            span = s.free - 0.06
            u = np.clip((t - s.launch - self.close - 0.03) / span, 0.0, 1.0)
            for i, b in enumerate(pose):
                b[:, 1:] += stroke(u, i) @ self.coeff / span**i
        self.pressure = np.zeros_like(t)
        self.horizontal = np.zeros((len(t), 3))
        return pose, h, v, a

    def initial_velocity(self, m, d, c, dx):
        if np.max(np.abs(dx)) > 1.0e-6:
            raise ValueError("Crouching from rest")

    def throttle(self, t, s):
        x = t - s.launch
        return (
            pulse(x, s, s.onset, self.close)
            + pulse(x, s, self.restart, s.airtime - s.onset) * s.settle_thrust / s.vertical
        )

    def setup(self, z, c, s):
        super().setup(z, c, s)
        self.cut = int(np.searchsorted(z["t"], s.launch + self.restart))
        if s.settle_thrust:
            z["throttle"][self.cut :] *= s.vertical / s.settle_thrust

    def apply(self, z, m, d, i):
        if i == self.cut:
            self.attitude = self.aim * self.launch_rotation
            self.levels = self.levels * (self.s.settle_thrust / self.s.vertical)
            self.a = self.s.settle_thrust
            self.cmd = self.levels
            self.next = i
        super().apply(z, m, d, i)


def reservoir(z, s, key):
    """Ideal common mechanical bus. Generator output is a generous upper
    bound, since hotel load and electrical losses are ignored. The pack
    is treated as part of the fixed mass. Neither its density nor cooling
    is known. Jet power is outside this circuit.
    """
    from .design_data import DATA

    t = z["t"][:-1]
    dt = t[1]
    dq = np.diff(z["qpos"][:, 7:], axis=0)
    work = z["tau"][:-1] * dq * 1.0e-6
    drawn = work.clip(min=0).sum(1)
    absorbed = (-work).clip(min=0).sum(1)
    squat = (t >= s.delay) & (t < s.delay + s.dip)
    drive = (t >= s.plant) & (t < s.launch + s.extend)
    after = t >= s.land - s.extend
    full = DATA[key]["generator_kW"] * 0.001
    regen = 0.60
    # This is an energy-only limit, with no cap on discharge power.
    deficit = drawn - regen * absorbed - dt * full
    required = np.cumsum(deficit[drive]).max()
    pre = -deficit[squat].sum() + s.hold * full
    return dict(
        crouch_recovered_MJ=regen * absorbed[squat].sum(),
        crouch_positive_MJ=drawn[squat].sum(),
        start_generator_MW=full,
        hold_charge_MJ=s.hold * full,
        regen_fraction=regen,
        ready_MJ=pre,
        drive_positive_MJ=drawn[drive].sum(),
        drive_absorbed_MJ=absorbed[drive].sum(),
        buffer_required_MJ=required,
        buffer_peak_MW=deficit[drive].max() / dt,
        additional_charge_s=max(0.0, required - pre) / full,
        fill_from_empty_s=required / full,
        descent_absorbed_MJ=absorbed[after].sum(),
        descent_positive_MJ=drawn[after].sum(),
        peak_absorption_MW=absorbed[after].max() / dt,
    )


def record(a, z, peak, dt):
    from .ms_propulsion import Engine

    s = a.s
    r = a.craft.vehicle("native")
    row = verify(a, z, peak, dt, RATES / r.speed)
    plume, n = inspect_plume(a, z)
    t = z["t"]
    i, j = np.searchsorted(t, [s.launch + a.close, s.launch + a.restart])
    cut = np.searchsorted(t, row["takeoff"])
    end = np.searchsorted(t, row["touchdown"])
    att = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
    turn = att[j] * att[i].inv()
    ang = turn.as_euler("ZYX", degrees=True)
    err = (a.aim.inv() * att[t > t[-1] - 0.5]).magnitude().max() / D2R
    fuel = Engine()
    tower = z["lowest"].min(1)
    scalar = z["u"].sum(1)
    foot = np.linalg.norm(
        z["feet"][:cut, :].reshape(-1, 2, 3)[:, :, :2] - z["feet"][0].reshape(2, 3)[:, :2], axis=-1
    )
    row.update(reservoir(z, s, a.key))
    thrust = z["thrust"]
    nforce = z["force_l"] + z["force_r"]
    row.update(
        hold_angle=err,
        coast_s=t[j] - t[i],
        coast_yaw_deg=ang[0],
        coast_pitch_deg=ang[1],
        coast_roll_deg=ang[2],
        commanded_yaw_deg=s.arm_turn,
        coast_impulse_Ns=dt * scalar[i:j].sum(),
        coast_momentum_drift_Nms=np.linalg.norm(z["H"][i:j] - z["H"][i], axis=1).max(),
        coast_momentum_Nms=np.linalg.norm(z["H"][i]),
        first_flare_error_deg=(a.attitude.inv() * att[j]).magnitude() / D2R,
        contact_speed_m_s=-z["velocity"][end, 2],
        landing_dvz_m_s=thrust[j:end, 2].sum() * dt / r.mass,
        landing_allowance_m_s2=s.settle_thrust,
        penetration_m=-tower.min(),
        plant_drift_m=foot.max(),
        apex_sole_m=tower.max(),
        rise_from_stand_m=z["com"][:, 2].max() - z["com"][0, 2],
        dip_m=z["com"][0, 2] - z["com"][:cut, 2].min(),
        stroke_m=z["com"][cut, 2] - z["com"][:cut, 2].min(),
        kick_g=nforce[:cut, 2].max() / (r.mass * G0),
        landing_g=nforce[end:, 2].max() / (r.mass * G0),
        impulse_Ns=dt * scalar[:-1].sum(),
        peak_nozzle_N=scalar.max(),
        isp_s=fuel.isp_s,
        legacy_kg=row.pop("fuel_kg"),
        fuel_kg=fuel.kilograms(dt * scalar[:-1].sum()),
        landing_kg=fuel.kilograms(dt * scalar[j:end].sum()),
        lead_s=a.lead,
        plume=plume,
        checks=n,
    )
    row["passed"] = bool(
        row["body"]
        and plume
        and row["demand"] < 1
        and row["rate"] < 1
        and row["margin"] > 0
        and row["hold_speed"] < 0.01
        and row["hold_spin"] < 0.10
        and row["hold_angle"] < 1.5
        and max(row["landing_drift_m"], row["plant_drift_m"]) < 0.10
        and row["trajectory_error"] < 0.025
        and row["coast_impulse_Ns"] < 1.0e-5
        and row["penetration_m"] < 0.01
    )
    return row


def check(job):
    from dataclasses import asdict

    from .design_data import DATA

    key, name, s, dt, out = job
    a = Crouch(key, s)
    r = a.craft.vehicle("native")
    z, peak = run(
        a.s,
        dt,
        source=a.src,
        guidance=a,
        motor_scale=TORQUE_NM / r.effort,
        servo_rate=6.0,
        contact_rate=6.0,
    )
    row = record(a, z, peak, dt)
    if row["peak_nozzle_N"] > DATA[key]["thrust_kgf"] * G0 + 1.0e-5:
        raise ArithmeticError("Total supply exceeded")
    row.update(case=name, settings=asdict(a.s))
    if dt == 0.0001:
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
        np.savez_compressed(out / f"{key}_{name}.npz", **{k: z[k] for k in keep})
    print(
        key,
        name,
        dt,
        row["passed"],
        *[
            f"{k}={row[k]:.5g}"
            for k in (
                "apex_sole_m",
                "hold_angle",
                "demand",
                "coast_yaw_deg",
                "kick_g",
                "landing_g",
                "contact_speed_m_s",
                "fuel_kg",
                "buffer_required_MJ",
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
    p.add_argument("--out", type=Path, default=Path("results/film/crouch"))
    args = p.parse_args()
    d = args.out
    d.mkdir(parents=True, exist_ok=True)
    cases = [
        ("catch", Spring()),
        ("coast", Spring(settle_thrust=0.0)),
        ("trim", Spring(settle_thrust=0.36)),
        ("straight", Spring(arm_turn=0.0)),
        ("now", Spring(hold=0.0)),
        ("wait", Spring(hold=3.0)),
        ("shallower", Spring(deep_knee=91.0)),
    ]
    jobs = [(k, name, s, dt, d) for dt in (0.0001, 0.00005) for name, s in cases for k in BIPEDS]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(check, jobs))
    save_csv(d / "catch.csv", [{k: v for k, v in r.items() if k != "settings"} for r in rows])
    (d / "catch.json").write_text(json.dumps(rows, allow_nan=False, indent=2) + "\n")


if __name__ == "__main__":
    main()
