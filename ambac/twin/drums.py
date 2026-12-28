"""A complete roll, including the servo time and recoil of rotating two pods.

Move freely to a differential pitch at zero momentum. Apply a matched
acceleration/braking pair about the transformed axis, cut thrust and retrace
the deployment. No resets, no reaction force on the free base.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .common import D2R
from .envelope import safe_limits
from .flight import PERIOD, AllocationError, flight
from .mobility import table
from .morph_turn import setup
from .morphology import DIRECTORY
from .path import Ref
from .slew import Stroke, rotation_field

FOLDER = DIRECTORY / "roll"


class Roll:
    def __init__(self, inv, tilt, angle, t1, t2, settle):
        q = inv.q0
        delta = np.array([tilt, 0.0, 0.0, -tilt, 0.0, 0.0]) * D2R
        self.q = q + delta
        self.out = out = rotation_field(inv.conn, delta, 320, q)
        self.goal = goal = Rotation.from_rotvec([angle * D2R, 0, 0])
        self.rv = out.inv().apply(goal.as_rotvec())
        self.up = Stroke(inv.rig, inv.conn, [delta], out, q0=q)
        self.down = Stroke(inv.rig, inv.conn, [-delta], out.inv(), q0=self.q, start=goal * out)
        self.jet_start = self.up.T if tilt else 0.0
        self.t1 = t1
        self.t2 = t2
        self.jet_cut = self.jet_start + t1 + t2 + settle
        self.T = self.jet_cut + (self.down.T if tilt else 0.0)

    def sample(self, t, T):
        a, b = self.t1, self.t2
        u = np.clip(t - self.jet_start, 0.0, a + b)
        vmax = 2.0 / (a + b)
        s = np.where(u < a, vmax * u * u / (2.0 * a), 1.0 - vmax * (a + b - u) ** 2 / (2.0 * b))
        ds = vmax * np.where(u < a, u / a, (a + b - u) / b)
        dds = vmax * np.where(u < a, 1.0 / a, -1.0 / b)
        dds[(t < self.jet_start) | (u >= a + b - 1.0e-10)] = 0.0
        r = (self.out * Rotation.from_rotvec(s[:, None] * self.rv)).as_quat()
        w = ds[:, None] * self.rv
        alpha = dds[:, None] * self.rv
        q = np.tile(self.q, (len(t), 1))
        v = np.zeros_like(q)
        acc = np.zeros_like(q)
        if self.jet_start > 0:
            for mask, stroke, origin in [
                (t < self.jet_start, self.up, 0.0),
                (t >= self.jet_cut, self.down, self.jet_cut),
            ]:
                if not np.any(mask):
                    continue
                h = stroke.sample(t[mask] - origin, stroke.T)
                r[mask], w[mask], alpha[mask] = h.R.as_quat(), h.w, h.alpha
                q[mask], v[mask], acc[mask] = h.q, h.dq, h.ddq
        z = np.zeros_like(w)
        return Ref(z, z, z, Rotation.from_quat(r), w, alpha, q, v, acc)


def trial(job):
    tilt, angle, resolution = job
    p, q, inv, _ = setup("oggo")
    dummy = Roll(inv, tilt, angle, 1.0, 1.0, 0.0)
    half, _ = safe_limits(inv.rig, dummy.q, 0.0)
    r = p.rig(blocked=[inv.rig.names[i] for i in np.flatnonzero(half < 0)])
    # Fixed-mount LP including the actual lever arms of both tilted engines.
    x = np.array(
        [r.allocate(r.at(dummy.q, alpha=sign * dummy.rv), peak=True)[1] for sign in (1.0, -1.0)]
    )
    duration = x * np.sqrt(2.0 / (0.86 * x.sum()))
    for gain in np.arange(1.0, 1.9, 0.03):
        t1, t2 = PERIOD * np.ceil(gain * duration / PERIOD)
        w = dummy.rv * 2.0 / (t1 + t2)
        # Along this geodesic the gyro terms are affine in squared speed.
        if max(r.allocate(r.at(dummy.q, omega=w, alpha=w / t), peak=True)[1] for t in (t1, -t2)) > 0.87:
            continue
        s = None
        for settle in (0.0, 0.20, 0.40, 0.80, 1.20, 2.40):
            plan = Roll(inv, tilt, angle, t1, t2, settle)
            try:
                z, s = flight(r, plan, plan.T, settle=0.0, resolution=resolution, reserve=0.9)
            except AllocationError:
                break
            if s["hold_pass"]:
                break
        else:
            continue
        if s and s["hold_pass"]:
            break
    else:
        raise ArithmeticError(("Pod roll failed", job))
    dt = s["step_s"]
    i = round(plan.jet_start / dt)
    j = round((plan.jet_start + t1) / dt)
    k = round(plan.jet_cut / dt)
    if z["u"][:i].any() or z["u"][k:].any() or np.max(abs(z["qpos"][i:k, 7:] - plan.q)) > 1.0e-6:
        raise AssertionError("Fired in transition")
    gap = p.clearance(z["qpos"][:, 7:])
    ret = float(abs(z["qpos"][-1, 7:] - q).max() / D2R)
    if ret > 0.001 or s["hold_error_deg"] > 0.001 or s["hold_error_m"] > 0.0001:
        raise AssertionError("Incomplete roll")
    phase = z["integrals"][[0, i, j, k, -1]]
    impulses = z["u"][:, r.main].sum(1) * dt
    row = dict(
        tilt_deg=tilt,
        target_deg=angle,
        resolution=resolution,
        prepare_s=plan.jet_start,
        accelerate_s=t1,
        brake_s=t2,
        settle_s=settle,
        recover_s=plan.T - plan.jet_cut,
        powered_s=plan.jet_cut - plan.jet_start,
        clearance_m=gap,
        blocked=list(r.blocked),
        preorientation_deg=(plan.out.as_rotvec() / D2R).tolist(),
        reset_error_deg=ret,
        main_accelerate_kNs=impulses[i:j].sum() * 0.001,
        main_brake_kNs=impulses[j:k].sum() * 0.001,
        stage_positive_work_kJ=(np.diff(phase[:, 7]) * 0.001).tolist(),
        passed=s["hold_pass"],
        **{
            key: s[key]
            for key in (
                "total_s",
                "peak_rate_deg_s",
                "path_error_deg",
                "fuel_kg",
                "work_kJ",
                "by_group",
                "torque_frac",
                "jet_frac",
                "speed_frac",
                "reserve",
                "hold_error_m",
                "hold_error_deg",
                "hold_rate_deg_s",
                "hold_speed_m_s",
                "P_error_Ns",
                "H_error_Nms",
                "energy_error_J",
            )
        },
    )
    if resolution == 4:
        np.savez_compressed(
            FOLDER / f"roll_{angle}_{tilt}.npz",
            **{k: z[k] for k in ("t", "qpos", "qvel", "com", "velocity", "H", "tau", "u", "integrals")},
        )
    print(
        angle,
        tilt,
        resolution,
        np.round([plan.jet_start, t1, t2, settle, plan.T, s["fuel_kg"], s["work_kJ"]], 3),
        flush=True,
    )
    return row


def scan(workers=8):
    FOLDER.mkdir(exist_ok=True, parents=True)
    jobs = [(t, a, 4) for t in (0, 15, 30, 45, 60, 75, 90) for a in (30, 90, 180)]
    jobs += [(t, 90, 8) for t in (0, 45, 90)]
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(trial, jobs))
    write(FOLDER / "summary.json", rows)
    table(FOLDER / "summary.csv", rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=8)
    scan(**vars(ap.parse_args()))
