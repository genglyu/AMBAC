"""Necessary time for a 30° rest-to-rest turn of a locked shape.

Bound |H| in the inertial frame by integrating from the initial and terminal ends.
The proof allows arbitrary switching and drops joint-effort restrictions. The
reported support bounds are evaluated in floating point with numerical padding.
"""

import argparse

import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull

from ambac.twin.common import G0
from ambac.twin.design_data import ORDER
from ambac.twin.mobility import sphere
from ambac.twin.ms_comparison import scenario
from scripts.conference.direct_records import template
from scripts.conference.media import OUT, pack, read

OUTPUT = OUT / "data/nozzle_bound.json"


def relaxed_support(B, caps, bank, demand, normals, *, stationary):
    """Upper envelope certified by the dual expression, not the primal LP objective."""
    # Forces in N. Two shared constraints. Optional zero net force in each block.
    matrix = np.stack([np.ones(len(caps)), bank.astype(float)])
    F, K = B[:3], B[3:]
    balance = dict(A_eq=F, b_eq=np.zeros(3)) if stationary else {}
    out = []
    for vector in normals:
        arm = vector @ K
        lp = linprog(
            -arm,
            A_ub=matrix,
            b_ub=demand,
            bounds=np.column_stack([np.zeros_like(caps), caps]),
            **balance,
        )
        if not lp.success:
            raise ArithmeticError(lp.message)
        lam = np.maximum(-lp.ineqlin.marginals, 0)
        eta = -lp.eqlin.marginals if stationary else np.zeros(3)
        # Any nonnegative lam and free eta give an upper bound by weak duality.
        extra = np.maximum(arm - lam @ matrix - eta @ F, 0.0)
        bound = lam @ demand + extra @ caps
        if not np.isclose(bound, -lp.fun, rtol=1e-7, atol=1e-5):
            raise ArithmeticError("Loose or inconsistent direction certificate")
        out.append(bound)
    return np.asarray(out)


def necessary(theta, inertia, moment, rate):
    # theta <= moment*T^2/(4 Imin) + Imax*rate*T/Imin
    a, b = moment * 0.25, inertia[-1] * rate
    c = inertia[0] * theta
    return 2 * c / (np.sqrt(b * b + 4 * a * c) + b)


def evaluate(key, level):
    _, ch, craft = template(key)
    r = craft.rig
    I = np.column_stack([r.at(ch.x.q, alpha=e).w[3:] for e in np.eye(3)])
    eig = np.linalg.eigvalsh(I)
    if eig[0] <= 0 or np.max(abs(I - I.T)) > 1e-7:
        raise ValueError("Not a positive locked inertia")
    B = r.at(ch.x.q).B[:, r.usable]
    normals = sphere(level)[0]
    halfspace = ConvexHull(normals).equations
    rho = float(np.min(-halfspace[:, 3] / np.linalg.norm(halfspace[:, :3], axis=1)))
    if not 0.8 < rho <= 1:
        raise ArithmeticError("Invalid covering radius")
    limit = np.array([scenario(key)[2] * G0, r.bank])
    report = dict(
        vehicle=key,
        eigenvalues_kg_m2=eig.tolist(),
        inradius=rho,
        directions=len(normals),
        valves=int(np.sum(r.usable)),
    )
    for stationary in (False, True):
        support = relaxed_support(
            B, r.caps[r.usable], r.aux[r.usable], limit, normals, stationary=stationary
        )
        # Conv(normals) contains the origin-centred ball of radius rho.
        # Thus |K u| <= max_j n_j^T K u / rho for every allowed valve vector.
        moment = float(np.max(support) * (1 + 1.0e-8) / rho)
        seconds = necessary(np.deg2rad(29.999), eig, moment, np.deg2rad(0.001))
        report["balanced" if stationary else "arbitrary"] = dict(
            moment_Nm=moment, lower_s=float(seconds), peak_support_Nm=float(max(support))
        )
    return report


def study():
    return dict(
        level=2,
        angle_deg=30.0,
        error_deg=0.001,
        rate_deg_s=0.001,
        results=[evaluate(k, 2) for k in ORDER],
    )


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("--verify", action="store_true")
    x = args.parse_args()
    data = study()
    if x.verify:
        if data != read(OUTPUT):
            raise ValueError("Different machine or bound")
    else:
        pack(OUTPUT, data)
    for row in data["results"]:
        print(row["vehicle"], *(round(row[k]["lower_s"], 4) for k in ("arbitrary", "balanced")))


if __name__ == "__main__":
    main()
