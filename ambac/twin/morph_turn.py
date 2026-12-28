"""Matched three-axis starts and unpowered stops on free-base mechanisms."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation

from .authority import DIRECTIONS
from .build import write
from .clearance import audit
from .common import D2R
from .effort import Vehicle
from .envelope import safe_limits
from .flight import PERIOD, AllocationError, flight
from .mobility import table
from .morphology import DIRECTORY, SPECS, Prototype
from .path import Ref, ready
from .slew import CAP, Inverse, Stroke, step

FOLDER = DIRECTORY / "turns"


class DiscreteTurn:
    """Rest-to-rest single-axis SO(3) geodesic. Three body components at once.

    Specify rates at the valve boundaries, with constant acceleration over each
    hold. Normalizing the trapezoidal integral prevents a spurious final spin.
    The simulator still integrates the physical moments of the allocated jets.
    """

    def __init__(self, q, rv):
        self.q = q
        self.rv = rv

    def sample(self, t, T):
        n = round(T / PERIOD)
        if n < 2:
            raise ValueError("A rest-to-rest turn needs at least two control intervals")
        w = step(np.linspace(0.0, 1.0, n + 1))[1]
        w /= np.trapezoid(w, dx=PERIOD)
        a = np.diff(w) / PERIOD
        p = np.r_[0.0, np.cumsum((w[:-1] + w[1:]) * 0.5 * PERIOD)]
        j = np.minimum(n, np.floor(t / PERIOD + 1.0e-9).astype(int))
        u = t - j * PERIOD
        alpha = np.r_[a, 0.0][j]
        s = p[j] + u * (w[j] + u * 0.5 * alpha)
        r = Rotation.from_rotvec(s[:, None] * self.rv)
        z = np.zeros((len(t), 3))
        q = np.broadcast_to(self.q, (len(t), len(self.q)))
        return Ref(
            z,
            z,
            z,
            r,
            (w[j] + u * alpha)[:, None] * self.rv,
            alpha[:, None] * self.rv,
            q,
            q * 0.0,
            q * 0.0,
        )


@lru_cache(maxsize=8)
def setup(key, gain=1.0):
    if key == "rx78":
        p = None
        q = ready()
        cap = CAP

        def constructor(**kw):
            return Vehicle(key, **kw)
    else:
        with TemporaryDirectory() as temp:
            p = Prototype(key, gain=gain).compile(Path(temp))
        q = p.q
        cap = np.full(len(q), 75.0 * D2R)
        constructor = p.rig
    base = constructor()
    half, _ = safe_limits(base, q, 0.0)
    blocked = [base.names[i] for i in np.flatnonzero(half < 0.0)]
    rcs = constructor(variant="rcs", blocked=blocked)
    inv = Inverse(base, learned=False, q0=q, cap=cap)
    return p, q, inv, rcs


def rate_map(key):
    _, q, inv, rcs = setup(key)
    r = inv.rig
    r.at(q)
    A = -np.linalg.solve(r.M[:6, :6], r.M[:6, 6:])[3:]
    I = inv.conn.matrices(q)
    if np.max(abs(A + np.linalg.solve(I[:, :3], I[:, 3:]))) > 1.0e-9:
        raise ArithmeticError("Inertia projection")

    def reach(n):
        result = linprog(
            np.r_[np.zeros(r.m.nu), -1.0],
            A_eq=np.column_stack([A * r.speed, -n]),
            b_eq=np.zeros(3),
            bounds=[(-1, 1)] * r.m.nu + [(0, None)],
            method="highs",
        )
        if not result.success:
            raise ArithmeticError("Rate LP")
        return float(result.x[-1] / D2R)

    # This is a local velocity map, not a possible jump from rest.
    return dict(
        axes_deg_s=[reach(n) for n in np.eye(3)],
        rate_map=A.tolist(),
        singular_values_deg_s=(np.linalg.svd(A * r.speed, compute_uv=False) / D2R).tolist(),
        locked_inertia_kg_m2=I[:, :3].tolist(),
        blocked=list(rcs.blocked),
    )


def rcs_run(v, q, rv, resolution):
    path = DiscreteTurn(q, rv)
    # At rest, pure-axis angular acceleration limits give a good timing guess.
    peak = max(v.allocate(v.at(q, alpha=s * rv), peak=True)[1] for s in (-1.0, 1.0))
    ticks = max(4, int(np.ceil(np.sqrt(5.774 * peak / 0.88) / PERIOD)))
    for extra in range(14):
        T = (ticks + extra) * PERIOD
        for settle in (0.0, 0.20, 0.60, 1.20, 2.40):
            try:
                z, stats = flight(v, path, T, resolution=resolution, settle=settle, reserve=0.88)
            except AllocationError:
                break
            if stats["hold_pass"]:
                return z, stats
    raise ArithmeticError("No RCS stop")


def trial(job, *, configure=setup, archive=FOLDER, recover=None):
    key, mode, index, angle, gain, resolution = job
    p, q, inv, rcs = configure(key, gain)
    v = inv.rig
    rv = DIRECTIONS[index] * D2R * angle
    name = f"{key}_{mode}_{index:02}_{int(angle * 100):03}_{round(gain * 100)}_{resolution}"
    common = dict(
        id=name,
        key=key,
        mode=mode,
        index=index,
        angle_deg=angle,
        effort_gain=gain,
        resolution=resolution,
        axis=DIRECTIONS[index].tolist(),
    )
    gap = None
    if recover is not None:
        common.update(path="locked" if mode == "rcs" else "direct", initial_failure=None)
    if mode == "rcs":
        z, stats = rcs_run(rcs, q, rv, resolution)
    else:
        try:
            x, _ = inv.optimize(rv, n=12)
            x, _ = inv.correct(rv, x, n=64)
            s = Stroke(v, inv.conn, [x], Rotation.from_rotvec(rv), q0=q)
            probes = q + np.linspace(0, 1, 151)[:, None] * x
            if p is not None:
                gap = p.clearance(probes)
            elif not audit(key, probes, False)["passed"]:
                raise ArithmeticError("Contact")
        except ArithmeticError as ex:
            if recover is None:
                if angle <= 1.0:
                    raise
                return dict(**common, passed=False, failure=str(ex))
            keys, info = recover(p, inv, rv)
            common.update(info)
            common["initial_failure"] = "contact" if "Contact" in str(ex) else "inverse"
            s = Stroke(v, inv.conn, keys, Rotation.from_rotvec(rv), q0=q)
        if recover is not None:
            common["coefficients_rad"] = s.keys.tolist()
        z, stats = flight(v, s, s.T, resolution=resolution, settle=0.0, passive=True)
        if z["u"].any():
            raise AssertionError("Jet on passive test")
    if not stats["hold_pass"]:
        raise AssertionError((name, stats))
    i = round(stats["total_s"] / stats["step_s"])
    if p is not None:
        gap = p.clearance(z["qpos"][: i + 1, 7:])
    if stats["P_error_Ns"] > 0.002 or stats["H_error_Nms"] > 0.002:
        raise ArithmeticError(("Conservation", name, stats))
    result = dict(
        **common,
        passed=True,
        clearance_m=gap,
        stroke_deg=np.rad2deg(z["qpos"][i, 7:] - q).tolist(),
        final_wxyz=z["qpos"][i, 3:7].tolist(),
        **{
            k: stats[k]
            for k in (
                "route_s",
                "total_s",
                "drift_s",
                "work_kJ",
                "fuel_kg",
                "peak_rate_deg_s",
                "peak_power_kW",
                "torque_frac",
                "speed_frac",
                "jet_frac",
                "reserve",
                "hold_error_deg",
                "hold_rate_deg_s",
                "hold_error_m",
                "hold_speed_m_s",
                "path_error_deg",
                "P_error_Ns",
                "H_error_Nms",
                "energy_error_J",
                "step_s",
            )
        },
    )
    if recover is not None and resolution == 6:
        # Retain every design-scale run at 100 Hz, on the valve boundaries.
        dest = archive / "records"
        dest.mkdir(exist_ok=True)
        np.savez_compressed(
            dest / (name + ".npz"),
            **{k: z[k][::6] for k in ("t", "qpos", "qvel", "com", "velocity", "u", "integrals")},
        )
    if index == 8 and gain == 1.0 and resolution == 6 and angle == 1.0:
        np.savez_compressed(
            archive / (name + ".npz"),
            **{k: z[k] for k in ("t", "qpos", "qvel", "com", "velocity", "H", "tau", "u", "integrals")},
        )
    return result


def scan(workers=8):
    FOLDER.mkdir(parents=True, exist_ok=True)
    keys = (*SPECS, "rx78")
    jobs = [(k, m, i, 1.0, 1.0, 6) for k in keys for m in ("ambac", "rcs") for i in range(26)]
    jobs += [(k, m, 8, 1.0, 1.0, 12) for k in keys for m in ("ambac", "rcs")]
    jobs += [(k, "ambac", i, 2.0, 1.0, 6) for k in keys for i in range(26)]
    jobs += [(k, "ambac", 8, 1.0, g, 6) for k in SPECS for g in (0.5, 2.0, 4.0)]
    with ProcessPoolExecutor(workers) as pool:
        raw = list(pool.map(trial, jobs))
    write(FOLDER / "rows.json", raw)
    table(FOLDER / "rows.csv", raw, [*raw[0], "failure"])
    summary = {}
    for k in keys:
        info = rate_map(k)
        for m in ("ambac", "rcs"):
            rows = [
                r
                for r in raw
                if r["key"] == k
                and r["mode"] == m
                and r["resolution"] == 6
                and r["angle_deg"] == 1.0
                and r["effort_gain"] == 1.0
            ]
            fine = next(r for r in raw if r["key"] == k and r["mode"] == m and r["resolution"] == 12)
            target = next(r for r in rows if r["index"] == 8)
            if len(rows) != 26 or not all(r["passed"] for r in rows):
                raise AssertionError(k)
            info[m] = dict(
                count=len(rows),
                median_time_s=float(np.median([r["total_s"] for r in rows])),
                max_time_s=max(r["total_s"] for r in rows),
                median_fuel_kg=float(np.median([r["fuel_kg"] for r in rows])),
                median_work_kJ=float(np.median([r["work_kJ"] for r in rows])),
                max_hold_error_deg=max(r["hold_error_deg"] for r in rows),
                max_hold_rate_deg_s=max(r["hold_rate_deg_s"] for r in rows),
                min_reserve=min(r["reserve"] for r in rows),
                example=target,
                refinement={
                    v: abs(fine[v] - target[v])
                    for v in ["work_kJ", "fuel_kg", "hold_error_deg", "total_s"]
                },
            )
        info["sensitivity"] = [r for r in raw if r["key"] == k and r["effort_gain"] != 1.0]
        info["open_2deg_pass"] = sum(
            r["key"] == k and r["angle_deg"] == 2.0 and r["passed"] for r in raw
        )
        summary[k] = info
        print(
            k,
            info["axes_deg_s"],
            info["ambac"]["median_time_s"],
            info["rcs"]["median_time_s"],
            info["open_2deg_pass"],
        )
    write(FOLDER / "summary.json", summary)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=8)
    scan(**vars(ap.parse_args()))
