"""Compare verified policies at a common downrange plane, not at engine cutoff."""

from pathlib import Path

import numpy as np

from .build import write
from .ms_trials import read
from .state_study import write_rows

PLANES = (30, 60, 100)
# A unit of regret is one second, twenty kg equivalent or 100 kJ positive work.
SCALES = (1.0, 20.0, 100.0)
COSTS = ("time_s", "fuel_kg", "work_kJ")


def crossing(z, distance):
    """Interpolate in the first bracketing interval of the integrated record."""
    along = z["along"]
    if not 0 < distance <= along.max():
        raise ValueError("Crossing lies outside this flight")
    i = int(np.flatnonzero(along >= distance)[0])
    if i == 0:
        raise ValueError("Initial state already past the gate")

    def value(v):
        return float(np.interp(distance, along[i - 1 : i + 1], v[i - 1 : i + 1]))

    return dict(
        distance_m=distance,
        time_s=value(z["t"]),
        fuel_kg=value(z["fuel"]),
        work_kJ=value(z["integrals"][:, 7]) * 0.001,
        speed_m_s=value(z["speed"]),
        cross_m=value(z["cross"]),
        attitude_deg=value(z["error"]),
    )


def rank(rows, weights=(1.0, 1.0, 1.0)):
    """Dimensionless weighted regret and Pareto membership on a finite menu."""
    if not rows or len({a["distance_m"] for a in rows}) != 1:
        raise ValueError("Compare candidates at a common plane")
    w = np.asarray(weights, float)
    if w.shape != (3,) or not np.isfinite(w).all() or np.min(w) < 0 or not w.sum():
        raise ValueError("Use three non-negative weights with nonzero sum")
    costs = np.array([[r[k] for k in COSTS] for r in rows])
    if not np.isfinite(costs).all() or (costs < 0.0).any():
        raise ValueError("Invalid trajectory costs")
    values = ((costs - costs.min(0)) / SCALES) @ (w / w.sum())
    result = []
    for r, c, score in zip(rows, costs, values, strict=True):
        dominated = np.any((costs <= c).all(1) & (costs < c).any(1))
        result.append(dict(r, pareto=not dominated, score=float(score)))
    return sorted(result, key=lambda r: r["score"])


def samples(z, row):
    """Full precision reference frames for a browser check without the NPZ."""
    times = [
        0.0,
        row["turn_start_s"] + 0.36,
        row["blade_s"],
        row["ignition_s"],
        row["cut_s"],
        row["total_s"],
    ]
    dt = row["dt_s"]
    if grip := row.get("pickup"):
        t = grip["grasp_s"]
        times.extend([grip["reach_s"], t - dt, t, t + dt, t + 0.48, grip["clear_s"]])
        if power := row.get("overlap"):
            times.extend([power["trim_s"], grip["clear_s"] + 0.32])
            times = sorted(set(times))
    if (unlock := row["release_s"]) is not None:
        times.extend([unlock - dt, unlock, unlock + dt])
    idx = np.rint(np.sort(times) / dt).astype(int)
    out = {k: z[k][idx].tolist() for k in ("t", "latched", "lit", "along", "speed")}
    if grip:
        out["grasped"] = z["grasped"][idx].tolist()
    np.testing.assert_allclose(out["t"], sorted(times), atol=1e-9)
    for k in ("qpos", "shield"):
        out[k] = z[k][idx, :3].tolist()
    out["u"] = z["u"][idx, :6].tolist()
    return out


def compare(folder, names):
    """Use the complete 2 ms history and check time against the 1 ms rerun."""
    by_plane = {distance: [] for distance in PLANES}
    snapshots = {}
    for name in names:
        root = Path(folder) / name
        a, b = (read(root / file) for file in ("result.json", "refined.json"))
        if not a["strict_pass"] or not b["strict_pass"]:
            raise ValueError(f"Rejected trajectory: {name}")
        with np.load(root / "flight.npz") as z:
            snapshots[name] = samples(z, a)
            for distance, group in by_plane.items():
                row = crossing(z, distance)
                if abs(row["time_s"] - b[f"t{distance}_s"]) > 2.0e-5:
                    raise ValueError(f"First passage has not converged: {name}")
                group.append(dict(name=name, **row))
    rows = [a for group in by_plane.values() for a in rank(group)]
    write_rows("crossings", rows, folder)
    write(Path(folder) / "samples.json", snapshots)
    return rows


if __name__ == "__main__":
    from .ms_rush import CASES, OUT

    compare(OUT, CASES)
