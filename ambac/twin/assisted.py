"""Controlled same-clock study of simultaneous body reconfiguration and RCS.

The 30-degree target, its 25 Hz body reference, the initial state and cutoff
match the locked RCS baseline. One dimensionless scale multiplies a joint
displacement estimated from initial inertia coupling. This is a limited
candidate family, not a minimum-propellant certificate.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import lru_cache

import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .clearance import audit
from .common import D2R
from .design import FOLDER as PROFILES
from .flight import AllocationError, flight
from .mobility import table
from .morph_turn import DiscreteTurn
from .profile_attitude import NAMES
from .profile_study import configure
from .slew import Stroke, step

OUT = PROFILES / "assisted"
GAINS = (0, 1, 2, 3, 4, 5, 7, 10, 15, 20, 30, 40, 50, 60, 70, 80, 90, 100)


class Coupled(DiscreteTurn):
    def __init__(self, q, vec, delta):
        super().__init__(q, vec)
        self.delta = delta

    def sample(self, t, T):
        body = super().sample(t, T)
        s, v, a = step(np.minimum(1.0, t / T)[:, None])
        return replace(body, q=self.q + s * self.delta, dq=v * self.delta / T, ddq=a * self.delta / T**2)


@lru_cache(maxsize=1)
def baselines():
    s = json.loads((PROFILES / "attitude/summary.json").read_text())
    return {r["key"]: r for r in s["rows"] if r["tag"] == "combined" and r["mode"] == "rcs"}


def candidate(key, gain):
    p, q, inv, r = configure(key, 1.0)
    base = baselines()[key]
    if abs(base["total_s"] - base["route_s"]) > 1e-8:
        raise ValueError("Expected a single motion interval")
    delta = np.array(base["relative_rotvec_rad"])
    dq = np.clip(inv.K @ delta, inv.lo, inv.hi) * gain / 100
    path = Coupled(q, delta, dq)
    return p, r, path, base["total_s"]


def test_job(job, *, save=True):
    key, gain = job
    p, rig, path, T = candidate(key, gain)
    stem = f"{key}_{gain:03}"
    probes = path.q + np.linspace(0, 1, 181)[:, None] * path.delta
    contact = audit(p.name, probes, rig.aux, prototype=p)
    row = dict(
        id=stem, key=key, gain_pct=gain, total_s=T, delta_deg=(path.delta / D2R).tolist(), passed=False
    )
    if contact["body"]:
        return dict(row, reason="contact")
    blocked = sorted(set(rig.blocked) | {item.split("/")[0] for item in contact["plume"]})
    r = p.rig(variant="rcs", blocked=blocked)
    row["blocked"] = list(r.blocked)
    checks = []
    for res in (6, 12):
        try:
            z, s = flight(r, path, T, resolution=res, settle=0, reserve=0.92)
        except AllocationError:
            return dict(row, reason="allocation")
        if z["u"][:, ~r.aux].any():
            raise AssertionError("Main thrust")
        if not audit(p.name, z["qpos"][:, 7:], z["u"] > 1e-7, prototype=p)["passed"]:
            return dict(row, reason="geometry")
        if not s["hold_pass"]:
            return dict(
                row, reason="drift", error_deg=s["hold_error_deg"], rate_deg_s=s["hold_rate_deg_s"]
            )
        if max(s["P_error_Ns"], s["H_error_Nms"]) > 0.002 or s["reserve"] < 0.09999:
            return dict(row, reason="residual or margin")
        start = round(T / s["step_s"])
        body = Rotation.from_quat(z["qpos"][start:, 3:7], scalar_first=True)
        err = (Rotation.from_rotvec(path.rv).inv() * body).magnitude().max() / D2R
        if err > 0.001:
            return dict(row, reason="target")
        checks.append(
            dict(
                resolution=res,
                target_error_deg=float(err),
                **{
                    k: s[k]
                    for k in (
                        "drift_s",
                        "fuel_kg",
                        "work_kJ",
                        "peak_power_kW",
                        "torque_frac",
                        "speed_frac",
                        "jet_frac",
                        "reserve",
                        "hold_error_deg",
                        "hold_rate_deg_s",
                        "hold_error_m",
                        "hold_speed_m_s",
                        "joint_drift_deg",
                        "P_error_Ns",
                        "H_error_Nms",
                        "energy_error_J",
                        "path_error_deg",
                    )
                },
            )
        )
        if res == 6:
            series = {
                k: z[k][::res].copy()
                for k in ("t", "qpos", "com", "velocity", "qvel", "tau", "u", "integrals")
            }
    if save:
        np.savez_compressed(OUT / "records" / (stem + ".npz"), **series)
    base = baselines()[key]
    saving = 100 * (1 - checks[0]["fuel_kg"] / base["fuel_kg"])
    if gain == 0 and abs(saving) > 1e-6:
        raise ArithmeticError(("Control mismatch", key, saving, blocked))
    return dict(row, passed=True, reason="verified", saving_pct=saving, refined=checks[1], **checks[0])


def retime(key, *, save=True):
    """A necessary control: what if the same time was given to pure AMBAC?"""
    p, q, inv, _ = configure(key, 1.0)
    rows = json.loads((PROFILES / "attitude/summary.json").read_text())["rows"]
    plan = next(r for r in rows if r["key"] == key and r["mode"] == "open")
    T = baselines()[key]["total_s"]
    if plan["cycles"] or plan["total_s"] > T:
        raise ValueError("This control only slows down a verified single stroke")
    path = Stroke(
        inv.rig, inv.conn, plan["tail_keys_rad"], Rotation.from_rotvec(plan["relative_rotvec_rad"]), q0=q
    )
    out = []
    for res in (6, 12):
        z, s = flight(inv.rig, path, T, resolution=res, settle=0, passive=True)
        if z["u"].any() or not s["hold_pass"] or max(s["P_error_Ns"], s["H_error_Nms"]) > 0.002:
            raise ArithmeticError("Invalid same-clock passive flight")
        out.append(
            dict(
                key=key,
                resolution=res,
                clearance_m=p.clearance(z["qpos"][:, 7:]),
                **{
                    k: s[k]
                    for k in (
                        "total_s",
                        "fuel_kg",
                        "work_kJ",
                        "peak_power_kW",
                        "reserve",
                        "hold_error_deg",
                        "hold_rate_deg_s",
                        "joint_drift_deg",
                        "P_error_Ns",
                        "H_error_Nms",
                    )
                },
            )
        )
        if save and res == 6:
            np.savez_compressed(
                OUT / "records" / (key + "_slow.npz"),
                **{
                    k: z[k][::6]
                    for k in ("t", "qpos", "com", "velocity", "qvel", "tau", "u", "integrals")
                },
            )
    return out


def controls():
    rows = [r for k in ("rx78", "zaku") for r in retime(k)]
    table(OUT / "slow.csv", rows)
    write(OUT / "slow.json", rows)
    return rows


def run(workers=6):
    (OUT / "records").mkdir(parents=True, exist_ok=True)
    jobs = [(k, gain) for k in NAMES for gain in GAINS]
    with ProcessPoolExecutor(workers) as pool:
        rows = []
        for row in pool.map(test_job, jobs):
            print(
                row["key"],
                row["gain_pct"],
                row["reason"],
                round(row.get("saving_pct", 0), 3),
                round(row.get("work_kJ", 0), 4),
                flush=True,
            )
            rows.append(row)
    write(OUT / "rows.json", rows)
    table(
        OUT / "rows.csv",
        rows,
        keys=[k for k in dict.fromkeys(n for r in rows for n in r) if k != "refined"],
    )
    table(OUT / "refined.csv", [dict(id=r["id"], **r["refined"]) for r in rows if r["passed"]])
    result = {}
    for k in NAMES:
        batch = [r for r in rows if r["key"] == k and r["passed"]]
        base = next(r for r in batch if r["gain_pct"] == 0)
        opt = min(batch, key=lambda r: r["fuel_kg"])
        result[k] = dict(verified=len(batch), control=base, best_fuel=opt)
    write(OUT / "summary.json", result)
    controls()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=6)
    run(cli.parse_args().workers)
