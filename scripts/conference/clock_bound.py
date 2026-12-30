"""A posteriori bounds on the clock problem for a fixed shape and spline space.

There is no optimization of shape, initial state, torque reserve or number
of clock coefficients.  Only the sampled inequalities are required here.
"""

import argparse
from pathlib import Path

import numpy as np
from scipy.optimize import linprog
from scipy.sparse import csr_matrix
from scipy.spatial.transform import Rotation

from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.gate import file_digest
from ambac.twin.control.spline import SETTINGS
from ambac.twin.control.spline_clock import Curve, requirements
from ambac.twin.design_data import ORDER
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_trim import FLIGHT
from ambac.twin.pace import T0, Timed, basis
from scripts.conference.media import OUT, pack, read


def bernstein(count, parts=32):
    """Cubic B-spline to four Bernstein coefficients on each subinterval."""
    n = parts * (count - 3)
    b, db = basis(count, np.linspace(0, 1, n + 1))
    u = np.stack((b[:-1], b[:-1] + db[:-1] / (3 * n), b[1:] - db[1:] / (3 * n), b[1:]), axis=1)
    if u.min() < -5e-14 or abs(u.sum(axis=2) - 1).max() > 5e-14:
        raise ArithmeticError("Invalid cubic conversion")
    return u


def envelope(p, z):
    coeff = p @ z
    if coeff.min() <= 0:
        raise ValueError("Not strictly positive")
    mean = coeff.mean(axis=1)
    upper = np.mean(coeff**-0.5)
    lower = np.mean(mean**-0.5)
    gradient = (-0.5 * mean**-1.5) @ p.mean(axis=1) / len(mean)
    return lower, upper, gradient


def witness(matrix, gradient):
    """Nonnegative multipliers with A^T lambda + gradient >= 0 for z >= 0."""
    if np.any(gradient >= 0) or not np.isfinite(gradient).all():
        raise ValueError("Expected strictly decreasing travel time")
    a = csr_matrix(matrix)
    g = gradient / np.max(abs(gradient))
    result = linprog(
        g,
        A_ub=a,
        b_ub=np.ones(a.shape[0]),
        bounds=(0, None),
        method="highs",
        options={"dual_feasibility_tolerance": 1e-9, "primal_feasibility_tolerance": 1e-9},
    )
    if not result.success:
        raise ArithmeticError(result.message)
    lam = np.maximum(-result.ineqlin.marginals, 0) * np.max(abs(gradient))
    base = a.T @ lam
    if np.any(base <= 0):
        raise ArithmeticError("Incomplete dual coverage")
    lam *= max(1.0, float(max(-gradient / base))) * (1 + 2e-9)
    rows = np.flatnonzero(lam)
    return rows, lam[rows]


def check(matrix, p, z, ids, weights):
    if (
        not np.isfinite(z).all()
        or np.min(z) <= 0
        or not np.isfinite(weights).all()
        or np.any(weights < 0)
        or len(ids) != len(weights)
        or len(set(ids)) != len(ids)
        or any(not 0 <= i < matrix.shape[0] for i in ids)
    ):
        raise ValueError("Invalid coefficients or multipliers")
    if np.max(matrix @ z) > 1:
        raise ValueError("Sampled speed/torque constraint violated")
    low, high, grad = envelope(p, z)
    excess = matrix[ids].T @ weights + grad
    if not np.all(excess >= 0):
        raise ArithmeticError("Dual feasibility test failed")
    bound = float(low - grad @ z - np.sum(weights))
    if not 0 < bound <= low <= high + 1e-11:
        raise ArithmeticError("Invalid clock enclosure")
    return dict(
        lower_s=bound,
        upper_s=float(high),
        quadrature_bracket_s=float(high - low),
        relative_gap=float(high / bound - 1),
        min_dual_slack=float(excess.min()),
    )


def problem(key, params, axis):
    name = key + FLIGHT[key][0]
    _, _, _, inv = initial(name)
    target = Rotation.from_rotvec(DIRECTIONS[axis] * np.pi / 6)
    curve = Curve(inv, target, params["offsets_rad"])
    timed = Timed(curve, np.array(params["clock_coefficients"]))
    n = len(timed.c)
    a, _, _ = requirements(inv, curve, n, n * 30, SETTINGS[name].limit)
    return timed, a, bernstein(n)


def bound_case(key, params, closed, axis):
    timed, a, p = problem(key, params, axis)
    z = timed.c / T0**2
    demand = float(np.max(a @ z))
    if demand > 1 + 1e-8:
        raise ArithmeticError((key, closed, demand))
    gain = (1 - 1e-11) / max(1.0, demand)
    z *= gain
    ids, weights = witness(a, envelope(p, z)[-1])
    limits = check(a, p, z, ids, weights)
    return dict(
        vehicle=key,
        axis=axis,
        closed=closed,
        clock=len(z),
        inequalities=a.shape[0],
        clock_continuous_s=timed.duration,
        clock_rounded_s=timed.seconds(),
        scale=gain,
        demand=demand,
        positive_rows=ids.tolist(),
        multipliers=weights.tolist(),
        **limits,
    )


def inputs(folder):
    free = read(folder / "shapes.json")["trajectories"]
    closed = {x["vehicle"]: x["controls"] for x in read(folder / "closed.json")["checks"]}
    for k in ORDER:
        for i in range(len(DIRECTIONS)):
            yield k, free[f"{k}-{i:02d}"], False, i
        yield k, closed[k], True, 8


def study(folder, verify=False):
    tags = {f: file_digest(folder / (f + ".json")) for f in ("shapes", "closed")}
    dest = folder / "clock_bound.json"
    if verify:
        table = read(dest)
        if table["source"] != tags or table["method"] != file_digest(Path(__file__)):
            raise ValueError("Bound method or source has changed")
    rows = []
    for i, (key, params, closed, axis) in enumerate(inputs(folder)):
        if verify:
            row = table["records"][i]
            if row["vehicle"] != key or row["closed"] != closed or row["axis"] != axis:
                raise ValueError("Mismatched shape")
            timed, a, p = problem(key, params, axis)
            demand = float(np.max(a @ (timed.c / T0**2)))
            gain = (1 - 1e-11) / max(1.0, demand)
            if (
                row["clock"] != len(timed.c)
                or row["inequalities"] != len(a)
                or abs(row["scale"] - gain) > 1e-13
                or abs(row["demand"] - demand) > 1e-10
                or abs(row["clock_continuous_s"] - timed.duration) > 1e-10
                or row["clock_rounded_s"] != timed.seconds()
            ):
                raise ValueError("Different clock")
            z = timed.c / T0**2 * row["scale"]
            result = check(a, p, z, row["positive_rows"], np.array(row["multipliers"]))
            for k, v in result.items():
                if abs(row[k] - v) > 1e-9:
                    raise ArithmeticError((k, row[k], v))
        else:
            row = bound_case(key, params, closed, axis)
        print(
            key,
            axis,
            closed,
            *(
                round(row[k], 8)
                for k in (
                    "lower_s",
                    "upper_s",
                    "relative_gap",
                    "quadrature_bracket_s",
                    "clock_rounded_s",
                )
            ),
            flush=True,
        )
        rows.append(row)
    if not verify:
        pack(dest, dict(source=tags, method=file_digest(Path(__file__)), records=rows))
    elif len(table["records"]) != len(rows):
        raise ValueError("Additional rows")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data", type=Path, default=OUT / "data")
    p.add_argument("--verify", action="store_true")
    args = p.parse_args()
    study(args.data, args.verify)
