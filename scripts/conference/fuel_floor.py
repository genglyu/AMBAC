"""Analytic lower bounds for an ideal rigid comparator with limited reaction wheels.

No path search is involved. A low bound cannot certify that a particular engine
is optimal; it can only separate a measured cooperative cost from the entire
class of locked-body trajectories under the stated assumptions.
"""

import argparse
import csv
from itertools import product
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.economy.plant import HORIZON, momentum
from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from scripts.conference import fuel
from scripts.conference.media import OUT, pack, read

ANGLE = np.pi / 6
EPS = np.deg2rad(0.001)
MARGIN_NS = 0.01
OUTPUT = OUT / "data" / "fuel_floor.json"
TABLE = OUT / "fuel_floor.csv"
SIGNS = np.asarray(list(product((-1, 1), repeat=3)), dtype=float).T


def norms(matrices):
    return np.linalg.norm(matrices, ord=2, axis=(1, 2))


def witnesses(inertia):
    """Identity bounds SO(3) distance. Other maps bound the motion of a material axis."""
    v = np.arange(256, dtype=float)
    ang = np.pi * (np.sqrt(5) - 1) * v
    z = (2 * v + 1) / len(v) - 1
    r = np.sqrt(1 - z * z)
    extra = np.stack([r * np.cos(ang), r * np.sin(ang), z], axis=1)
    axes = np.vstack([np.linalg.eigh(inertia)[1].T, DIRECTIONS, extra])
    axes /= np.linalg.norm(axes, axis=1)[:, None]
    orthogonal = np.eye(3) - np.einsum("ij,ik->ijk", axes, axes)
    return axes, np.concatenate([np.eye(3)[None, :, :], orthogonal])


def travel(target, axes):
    dot = np.einsum("ij,ij->i", axes, target.apply(axes))
    distances = np.r_[target.magnitude(), np.arccos(np.clip(dot, -1, 1))]
    return np.maximum(0, distances - EPS)


def corner_radius(transform, cap):
    """A convex norm on a closed box attains its maximum at a vertex."""
    return np.linalg.norm(transform @ (cap[:, None] * SIGNS), axis=1).max(axis=1)


def hardware(a):
    I = momentum(a.rig.m, a.start)[1][:, :3]
    if not np.allclose(I, I.T, rtol=0, atol=1e-7) or min(np.linalg.eigvalsh(I)) <= a.inertia:
        raise ValueError("Expected positive definite effective inertia")
    # Every installed, enabled port is included even if its plume would be blocked.
    B = a.rig.at(a.start).B[:, a.ids]
    if not np.allclose(np.linalg.norm(B[:3], axis=0), 1, rtol=0, atol=1e-10):
        raise ValueError("Thruster force convention changed")
    lever = np.linalg.norm(B[3:], axis=0).max()
    gear = a.rig.m
    if (
        not np.allclose(gear.body_inertia[-3:], a.inertia, rtol=1e-10)
        or not np.array_equal(gear.jnt_axis[-3:], np.eye(3))
        or np.any(gear.dof_damping[-3:])
        or np.any(gear.dof_armature[-3:])
    ):
        raise ValueError("Only ideal independent spherical rotors are covered")
    # The verifier admits 1 ppm at the drive envelope and 1e-8 rad/s
    # when a wheel is held fixed. Include both tolerances conservatively.
    return dict(
        I=I,
        J=a.inertia,
        lever=float(lever),
        limit=a.scale * a.fraction * 1.000001 + a.inertia * 1e-8,
        effort=a.rig.effort[-3:] * 1.000001,
    )


def bound(target, *, I, J, lever, limit, effort):
    T = HORIZON
    axes, P = witnesses(I)
    length = travel(target, axes)
    residue = EPS * (np.linalg.norm(I, 2) + np.sqrt(3) * J)
    U = P @ np.linalg.inv(I)
    W = P @ np.linalg.inv(I - J * np.eye(3))
    a = corner_radius(U, limit)
    b = norms(U)
    c = corner_radius(W, effort)
    d = 2 * np.sqrt(3) * J * EPS * norms(W)
    # The i-th cyclic momentum p_i = J (omega_i + Omega_i) starts at
    # zero, p'_i = tau_i. The two end bounds give a ramp on each half.
    width = np.clip((a - d) / c, 0, T / 2)
    area = T * a - 2 * (a - d) * width + c * width**2
    if np.any(area < -1e-12) or np.any(area > T * a + 1e-12):
        raise ValueError("Invalid projected rotor budget")

    def lower(wheel, scale):
        return np.maximum(0, (2 * (length - wheel) / (T * scale) - residue) / lever)

    free = lower(T * a, b)
    torque = lower(area, np.maximum(b, norms(W)))
    k = int(np.argmax(np.maximum(free, torque)))
    ramp = bool(torque[k] > free[k])
    return dict(
        lever_m=lever,
        max_terminal_Nms=float(residue),
        hub_only_Ns=float(free[0]),
        capacity_Ns=float(max(free)),
        floor_Ns=float(max(free[k], torque[k])),
        torque_bound=ramp,
        projected=bool(k),
        witness=axes[k - 1].tolist() if k else None,
        distance_rad=float(length[k]),
        rotor_allowance_rad=float(area[k] if ramp else T * a[k]),
        inverse_norm=float(max(b[k], norms(W)[k]) if ramp else b[k]),
    )


def compare(source, settings, direction):
    target = Rotation.from_rotvec(ANGLE * np.asarray(direction))
    row = bound(target, **settings)
    before, after = [float(source[k]) for k in ("baseline_Ns", "selected_Ns")]
    if before + MARGIN_NS < row["floor_Ns"] or row["capacity_Ns"] > row["floor_Ns"] + 1e-8:
        raise ValueError("Comparator outside analytic bound")
    return dict(
        trial=source["trial"],
        vehicle=source["vehicle"],
        axis=int(source["axis"]),
        capacity=source["capacity"],
        locked_Ns=before,
        active_Ns=after,
        **row,
        below_capacity=after + MARGIN_NS < row["capacity_Ns"],
        below_floor=after + MARGIN_NS < row["floor_Ns"],
    )


def report():
    rows = []
    params = {}
    with fuel.TABLE.open(newline="") as f:
        for line, slot in zip(csv.DictReader(f), fuel.designs(), strict=True):
            key, axis, kind = slot
            if line["trial"] != fuel.label(*slot):
                raise ValueError("Unexpected baseline order")
            if (key, kind) not in params:
                a, _ = fuel.assembly(key, 8, kind)
                params[key, kind] = hardware(a)
            rows.append(compare(line, params[key, kind], DIRECTIONS[axis]))

    def rollup(selection):
        return dict(
            count=len(selection),
            below_capacity=sum(r["below_capacity"] for r in selection),
            below_floor=sum(r["below_floor"] for r in selection),
            zero_lower=sum(r["floor_Ns"] == 0 for r in selection),
            separated_with_firing=sum(r["below_floor"] and r["active_Ns"] > 0 for r in selection),
            minimum_gap_Ns=min(
                (r["floor_Ns"] - r["active_Ns"] for r in selection if r["below_floor"]),
                default=None,
            ),
        )

    groups = {}
    for kind in fuel.economy.STUDIES:
        part = [r for r in rows if r["capacity"] == kind]
        groups[kind] = dict(
            all=rollup(part),
            vehicles={k: rollup([r for r in part if r["vehicle"] == k]) for k in ORDER},
        )
    return dict(
        schema="ambac.economy.lower/1",
        margin_Ns=MARGIN_NS,
        angle_deg=30,
        seconds=HORIZON,
        input=file_digest(fuel.TABLE),
        code=file_digest(Path(__file__)),
        rows=rows,
        summary=groups,
    )


def save(create):
    doc = report()
    rows = doc["rows"]
    if create:
        with TABLE.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
        doc["table"] = file_digest(TABLE)
        pack(OUTPUT, doc)
    else:
        doc["table"] = file_digest(TABLE)
        if read(OUTPUT) != doc:
            raise ValueError("Lower-bound data have changed")
    return doc


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--create", action="store_true")
    for k, v in save(parser.parse_args().create)["summary"].items():
        print(k, v["all"])
