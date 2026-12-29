"""Local AMBAC reaction authority under a common normalized joint budget."""

import argparse
from copy import copy
from pathlib import Path

import mujoco as mj
import numpy as np

from ambac.twin.build import write
from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_trim import FLIGHT

AXIS = np.array([-1.0, 1.0, 1.0]) / np.sqrt(3)
DIRECTIONS = np.vstack((np.eye(3), AXIS))


def ellipsoid(mapping):
    # With a unit Euclidean bound on the actuator coordinates, the image
    # of the unit ball has semi-axes sigma_i. Radial reach is not support.
    u, sigma, _ = np.linalg.svd(mapping, full_matrices=False)
    if sigma[-1] < 1.0e-9:
        raise ArithmeticError("Lost a local axis")
    radial = 1.0 / np.linalg.norm((DIRECTIONS @ u) / sigma, axis=1)
    return dict(
        semiaxes=np.rad2deg(sigma).tolist(),
        body_basis=u.tolist(),
        radial=np.rad2deg(radial).tolist(),
        isotropy=float(sigma[-1] / sigma[0]),
    )


def redistribute(m, fraction):
    """Increase total forearm mass by a fraction of gross mass, conserving total mass."""
    moved = fraction * float(m.body_mass.sum())
    for key, change in (("hull", -moved), ("fore_l", moved / 2), ("fore_r", moved / 2)):
        i = m.body(key).id
        if m.body_mass[i] + change <= 0:
            raise ValueError("Impossible mass assignment")
        gain = 1 + change / m.body_mass[i]
        m.body_mass[i] *= gain
        m.body_inertia[i] *= gain
    mj.mj_setConst(m, mj.MjData(m))


def analyze(name, fraction=0.0, arms_only=False):
    req, rig, c, _ = initial(name + FLIGHT[name][0])
    m = copy(rig.m)
    if fraction:
        redistribute(m, fraction)
    d = mj.MjData(m)
    d.qpos[:] = c.x.pos
    mj.mj_forward(m, d)
    if (
        np.max(abs(d.qacc)) > 1e-7
        or m.nv != m.nu + 6
        or not np.allclose(m.body_mass.sum(), rig.m.body_mass.sum(), rtol=0, atol=1e-7)
    ):
        raise ValueError("Not a stationary free body of the same mass")
    mat = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, mat)
    # A prescribed shape rate at zero momentum fixes the complete floating twist.
    base = -np.linalg.solve(mat[:6, :6], mat[:6, 6:])
    indices = np.arange(m.nu)
    if arms_only:
        if name not in ("rx78", "zaku"):
            raise ValueError("No lower limbs to fix")
        indices = np.array([j for j in indices if m.joint(j + 1).name.startswith(("shoulder", "elbow"))])
        if len(indices) != 8:
            raise ValueError("Changed arm layout")
    basis = base[:, indices]
    k = basis[3:]
    h = (mat[6:, 6:] + mat[6:, :6] @ base)[np.ix_(indices, indices)]
    np.linalg.cholesky(h)
    speed = rig.speed[indices]
    effort = rig.effort[indices]
    V = k * speed
    A = np.linalg.solve(h, k.T).T * effort
    inverse_energy = k @ np.linalg.solve(h, k.T)
    omega = AXIS * np.deg2rad(1.0)
    y = np.linalg.solve(inverse_energy, omega)
    rates = np.linalg.solve(h, k.T @ y)
    energy = 0.5 * float(omega @ y)
    if (
        not np.allclose(k @ rates, omega, atol=1e-10, rtol=0)
        or abs(0.5 * rates @ h @ rates - energy) > 1e-8
    ):
        raise ArithmeticError("Invalid directional energy")
    # Independent engine checks, at rest and without any controller callback.
    # In the ideal lock ablation the suppressed rows need an external constraint
    # reaction, approximated here by the generalized motor effort of those rows.
    residuals = []
    for axis in np.vstack((DIRECTIONS, np.linalg.svd(V, full_matrices=False)[0].T)):
        d.qvel[:] = 0
        d.ctrl[:] = 0
        use = np.linalg.lstsq(V, axis, rcond=None)[0]
        dq = speed * use / np.linalg.norm(use)
        d.qvel[:6] = basis @ dq
        d.qvel[6 + indices] = dq
        mj.mj_forward(m, d)
        mj.mj_subtreeVel(m, d)
        p = np.linalg.norm(m.body_mass.sum() * d.subtree_linvel[0])
        angular = np.linalg.norm(d.subtree_angmom[0])
        d.qvel[:] = 0
        motor = np.linalg.lstsq(A, axis, rcond=None)[0]
        throttle = motor / np.linalg.norm(motor)
        effort_active = effort * throttle
        predicted = A @ throttle
        d.ctrl[indices] = effort_active
        if arms_only:
            # Ideal passive locks, outside the active effort budget.
            ddq = np.zeros(m.nu)
            ddq[indices] = np.linalg.solve(h, effort_active)
            reaction = (mat[6:, 6:] + mat[6:, :6] @ base) @ ddq
            reaction[indices] = 0
            d.qfrc_applied[6:] = reaction
        mj.mj_forward(m, d)
        residuals.append([p, angular, np.linalg.norm(d.qacc[3:6] - predicted)])
    peak = np.max(residuals, axis=0)
    if np.any(peak > np.array([1e-6, 1e-6, 1e-7])):
        raise ArithmeticError(f"Engine disagreement {name} {peak}")
    return dict(
        vehicle=name,
        model=req.craft.name,
        mass_kg=float(m.body_mass.sum()),
        forearm_fraction=float(
            sum(m.body_mass[m.body(k).id] for k in ("fore_l", "fore_r")) / m.body_mass.sum()
        ),
        shifted_fraction=fraction,
        arms_only=arms_only,
        active_axes=[m.joint(j + 1).name for j in indices],
        speed_deg_s=ellipsoid(V),
        acceleration_deg_s2=ellipsoid(A),
        minimum_energy_J_at_one_deg_s=energy,
        minimum_energy_rate_budget=float(np.linalg.norm(rates / speed)),
        engine_error=peak.tolist(),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    results = [analyze(name, fraction) for name in ORDER for fraction in (0.0, -0.01, 0.01, 0.03, 0.05)]
    results.extend(analyze(name, arms_only=True) for name in ORDER[:2])
    write(
        args.output,
        dict(
            method=file_digest(Path(__file__)),
            engine=mj.__version__,
            directions=DIRECTIONS.tolist(),
            results=results,
        ),
    )
    for r in results:
        print(
            r["vehicle"],
            r["shifted_fraction"],
            int(r["arms_only"]),
            *[
                np.round([r[k]["semiaxes"][-1], r[k]["radial"][-1]], 2).tolist()
                for k in ("speed_deg_s", "acceleration_deg_s2")
            ],
            round(r["minimum_energy_J_at_one_deg_s"], 2),
        )


if __name__ == "__main__":
    main()
