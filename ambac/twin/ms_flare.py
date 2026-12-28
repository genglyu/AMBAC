"""Replan the final leg stroke from the measured free flight after valve cutoff.

The baseline and the alternative share ascent, coast, actuator ratings and
the commanded braking jets. No contact impulse or root motion is prescribed.
Only desired joint motion and inverse-dynamics feedforward are revised.
"""

from dataclasses import dataclass, replace

import numpy as np
from scipy.interpolate import BPoly
from scipy.optimize import brentq

from .common import G0
from .ms_bound import TORQUE_NM
from .ms_crouch import Crouch, Spring, ramp, record
from .surface import run


@dataclass(frozen=True)
class Flare:
    early_s: float = 0.008
    ramp_ratio: float = 0.12
    knee_deg: float = 99.0
    measured: bool = True
    loss: float = 0.0


def law(v, stroke, edge, g=G0):
    """Analytic integral of a flat support pulse with smooth edges.

    The net acceleration starts at -g and returns to zero. The pulse
    starts and ends with zero jerk. Positive v denotes downward speed.
    """
    if min(v, stroke, g) <= 0.0 or not 0.0 < edge <= 0.5:
        raise ValueError("Invalid landing conditions")
    duration = brentq(
        lambda t: 0.5 * v * t + g * (0.25 * edge - edge**2 / 7) * t * t - stroke,
        0.0,
        2.0 * stroke / v,
    )
    r = edge * duration
    peak = (v + g * (duration - r * 0.5)) / (duration - r)

    def change(t, order):
        t = np.asarray(t)
        if np.any(t < 0.0) or np.any(t > duration + 1.0e-9) or order not in (0, 1, 2):
            raise ValueError("Sample outside the braking stroke")
        ballistic = (-g, -v - g * t, -v * t - 0.5 * g * t * t)[order]
        return ballistic + peak * ramp(t, r, order) - (peak - g) * ramp(t - duration + r, r, order)

    return duration, peak, change


class Approach(Crouch):
    def __init__(self, key, cfg):
        if not (0 <= cfg.early_s < 0.018 and 0 <= cfg.loss < 1):
            raise ValueError("Outside planned approach window")
        super().__init__(key, Spring())
        self.cfg = cfg
        self.original = self.s
        self.s = replace(self.s, flight_time=self.s.flight_time - cfg.early_s, rest=self.s.rest + 0.1)
        self.height_offset = 0.0
        self.velocity_offset = 0.0

    def throttle(self, t, s):
        # A different contact time must not buy extra impulse.
        return super().throttle(t, self.original)

    def motion(self, c, s, t):
        state, h, v, a = super().motion(c, s, t)
        self.curve = c
        self.state = state
        self.profile = h, v, a
        return state, h, v, a

    def setup(self, z, c, s):
        super().setup(z, c, s)
        self.last = int(np.searchsorted(z["t"], self.original.land - s.onset))
        # The unannounced loss reduces real force at all active nozzles
        # after the shape loop. Existing inertial feedback stays active.
        z["throttle"][self.cut :] *= 1.0 - self.cfg.loss

    def plan(self, z, m, d, i):
        s, c = self.s, self.curve
        gap = s.land - z["t"][i]
        nominal_h = self.hz[i] + gap * self.vz[i] - 0.5 * s.g * gap**2
        nominal_v = s.g * gap - self.vz[i]
        h = d.subtree_com[1, 2] + gap * d.subtree_linvel[1, 2] - 0.5 * s.g * gap**2
        v = s.g * gap - d.subtree_linvel[1, 2]
        self.height_offset = h - nominal_h
        self.velocity_offset = v - nominal_v
        if not self.cfg.measured:
            h, v = nominal_h, nominal_v
        base, stand = c.height([self.cfg.knee_deg, s.start_knee])
        duration, self.target_peak, pulse = law(v, h - base, self.cfg.ramp_ratio, s.g)
        self.planned = duration
        self.travel = h - base
        self.anticipated = v
        # Refit the free swing from the current *reference* state.
        # At contact the foot should be stationary in the ground frame.
        initial = [a[i] for a in self.profile]
        approach = BPoly.from_derivatives([-gap, 0.0], [initial, [h, -v, -s.g]])
        recover = BPoly.from_derivatives(
            [duration, duration + s.dip], [[base, 0.0, 0.0], [stand, 0.0, 0.0]]
        )
        window = slice(i, len(z["t"]))
        t = z["t"][window] - s.land
        airborne = t < 0.0
        compress = (t >= 0) & (t < duration)
        return_to_stand = (t >= duration) & (t < duration + s.dip)
        for order, arr in enumerate(self.profile):
            data = arr[window]
            data[:] = 0.0 if order else stand
            data[airborne] = approach(t[airborne], order)
            data[compress] = pulse(t[compress], 2 - order) + (0 if order else h)
            data[return_to_stand] = recover(t[return_to_stand], order)
        ref = c.evaluate(*(a[window] for a in self.profile))
        for old, new in zip(self.state, ref, strict=True):
            old[window] = new
        load = np.where(airborne, 0.0, m.body_mass.sum() * (s.g + self.profile[2][window]))
        if load.min() < -1.0e-6:
            raise ArithmeticError("Ground cannot pull")
        z["normal_cmd"][window] = load
        z["loads"][window] = 0.5 * load[:, None]

    def apply(self, z, m, d, i):
        if i == self.last:
            self.plan(z, m, d, i)
        super().apply(z, m, d, i)


def simulate(key, cfg, dt, keep=False):
    a = Approach(key, cfg)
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
    row.update(
        early_ms=1000 * cfg.early_s,
        edge=cfg.ramp_ratio,
        knee=cfg.knee_deg,
        feedback=cfg.measured,
        loss=cfg.loss,
        proposal_s=a.planned,
        proposal_g=a.target_peak / G0,
        forecast_height_error_m=a.height_offset,
        forecast_speed_error_m_s=a.velocity_offset,
        travel_m=a.travel,
        timing_error_s=row["touchdown"] - a.s.land,
        cutoff_s=z["t"][a.last],
        planned_contact_s=a.s.land,
    )
    from .design_data import DATA

    if row["peak_nozzle_N"] > DATA[key]["thrust_kgf"] * G0 + 1.0e-5:
        raise ArithmeticError("Total supply exceeded")
    # Inspect actual reactions separately from the proposed support profile.
    when = z["t"] - a.s.land
    ids = np.flatnonzero((when >= -0.085) & (when <= 0.32))
    n = (z["force_l"][ids, 2] + z["force_r"][ids, 2]) / (r.mass * G0)
    length = round(0.01 / dt)
    row.update(
        avg_10ms_g=np.convolve(n, np.ones(length) / length, "valid").max(),
        floor_impulse_Ns=n.sum() * r.mass * G0 * dt,
        knee_at_entry_deg=np.rad2deg(z["qpos"][np.searchsorted(z["t"], row["touchdown"]), 7 + 11]),
        closing_height_m=z["com"][a.last, 2],
        closing_v_m_s=z["velocity"][a.last, 2],
        first_floor_error_mm=z["lowest"][np.searchsorted(z["t"], row["touchdown"])].min() * 1000.0,
    )
    if keep:
        z["lip"] = a.rig.steering.sites(a.rig.steering_axes)
        return row, z
    return row


CASES = {
    "reach": Flare(),
    "retime10": Flare(loss=0.10),
    "fixed10": Flare(loss=0.10, measured=False),
    "long": Flare(early_s=0.012),
    "retime05": Flare(loss=0.05),
    "fixed05": Flare(loss=0.05, measured=False),
    "flat": Flare(early_s=0.0),
    "preset": Flare(measured=False),
    "round": Flare(ramp_ratio=0.24),
}


def trial(job):
    k, case, dt, folder = job
    row, z = simulate(k, CASES[case], dt, keep=True)
    row["case"] = case
    if dt == 0.0001 and case in ("reach", "fixed10", "retime10"):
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
            "tau",
            "names",
            "normal_cmd",
        )
        np.savez_compressed(folder / f"{k}_{case}.npz", **{n: z[n] for n in keep})
    print(
        k,
        case,
        dt,
        row["passed"],
        *[
            f"{n}={row[n]:.5g}"
            for n in ("landing_g", "avg_10ms_g", "landing_drift_m", "demand", "rate", "hold_angle")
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
    p.add_argument("--out", type=Path, default=Path("results/film/flare"))
    args = p.parse_args()
    d = args.out
    d.mkdir(exist_ok=True, parents=True)
    jobs = [(k, case, dt, d) for case in CASES for dt in (0.00005, 0.0001) for k in BIPEDS]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(trial, jobs))
    save_csv(d / "approach.csv", rows)
    (d / "approach.json").write_text(json.dumps(rows, allow_nan=False, indent=2) + "\n")


if __name__ == "__main__":
    main()
