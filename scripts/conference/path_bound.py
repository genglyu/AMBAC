"""Pointwise elimination of phase acceleration on a fixed joint path.

A necessary condition even when the clock family and acceleration
continuity are relaxed. Only the analytic integral is a lower bound.
The reported values are numerical quadratures, not interval proofs.
"""

import argparse
from pathlib import Path

import numpy as np
from scipy.integrate import simpson
from scipy.spatial.transform import Rotation

from ambac.retiming import inertial_tangent
from ambac.spatial import Arc
from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.gate import file_digest
from ambac.twin.control.spline import SETTINGS
from ambac.twin.control.spline_clock import Curve
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_trim import FLIGHT
from scripts.conference.clock_bound import inputs
from scripts.conference.media import OUT, pack


def eliminate(v, a, l):
    """Normalized speed, torque at sdot=1, and coefficient of sddot."""
    if not (a.ndim == 2 and a.shape == l.shape == v.shape and np.isfinite([a, l, v]).all()):
        raise ValueError("Inconsistent or nonfinite arrays")
    speed = np.max(abs(v), axis=1)
    # For l_j=0 a single row already bounds squared speed.
    square = np.max(np.where(l == 0, abs(a), 0.0), axis=1)
    for j in range(1, a.shape[1]):
        numer = abs(a[:, j : j + 1] * l[:, :j] - a[:, :j] * l[:, j : j + 1])
        denom = abs(l[:, j : j + 1]) + abs(l[:, :j])
        pair = np.divide(numer, denom, out=np.zeros_like(numer), where=denom > 0)
        square = np.maximum(square, np.max(pair, axis=1))
    return speed, np.sqrt(square)


def integral(speed, torque, k):
    if k <= 0 or k > 1:
        raise ValueError("Expected a common reserve in (0,1]")
    n = len(speed) - 1
    s = speed / k
    limit = np.maximum(s, torque / np.sqrt(k))
    return dict(speed_s=float(simpson(s, dx=1 / n)), combined_s=float(simpson(limit, dx=1 / n)))


def one(key, params, closed, axis):
    name = key + FLIGHT[key][0]
    _, rig, _, inv = initial(name)
    reference = Curve(inv, Rotation.from_rotvec(DIRECTIONS[axis] * np.pi / 6), params["offsets_rad"])
    n = len(reference.controls) * 160
    q, v, acc = reference.shape(np.linspace(0, 1, n + 1))
    path = Arc(inv.conn, reference.controls, n, trajectory=(q, v, acc))
    a = path.effort(np.zeros(3))[0]
    l = inertial_tangent(inv.conn, q, v)
    speed, torque = eliminate(v / rig.speed, a / rig.effort, l / rig.effort)
    k = SETTINGS[name].limit
    return dict(
        vehicle=key,
        closed=closed,
        axis=axis,
        intervals=n,
        reserve=k,
        full=integral(speed, torque, 1.0),
        coarse=integral(speed[::2], torque[::2], 1.0),
        guarded=integral(speed, torque, k),
        coarse_guarded=integral(speed[::2], torque[::2], k),
    )


def study(folder):
    source = {f: file_digest(folder / (f + ".json")) for f in ("shapes", "closed")}
    records = []
    for args in inputs(folder):
        row = one(*args)
        print(
            row["vehicle"],
            row["axis"],
            row["closed"],
            round(row["full"]["combined_s"], 4),
            round(row["guarded"]["combined_s"], 4),
            flush=True,
        )
        records.append(row)
    pack(
        folder / "path_bound.json",
        dict(source=source, method=file_digest(Path(__file__)), records=records),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data", type=Path, default=OUT / "data")
    study(p.parse_args().data)
