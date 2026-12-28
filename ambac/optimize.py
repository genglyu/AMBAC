"""Find lower-load continuous loops for an illustrative 180° / 3 s turn."""

import json
from pathlib import Path

import numpy as np
import torch
from scipy.optimize import LinearConstraint, minimize

from . import continuous, reduced
from .dynamics import G0, load_model


def peak(x):
    scale = x.abs().max().detach().clamp_min(1)
    return scale * ((x / scale).abs() ** 24).mean() ** (1 / 24)


def solve(m, cycles, ramp):
    # Full maneuver and unwarped single period, both differentiable in the
    # Fourier coefficients. The latter enforces the desired geometric phase.
    u = np.linspace(0, 1, 129 * cycles + 1)
    full = torch.tensor(continuous.basis(u, cycles, 3, ramp))
    loop = torch.tensor(continuous.basis(np.linspace(0, 1, 513), 1, 1, 0))
    n = continuous.HARMONICS

    def equality(x):
        coeff = torch.tensor(x, requires_grad=True)
        q, v, acc = (loop * coeff.reshape(2, n)).sum(-1)
        w, _ = reduced.humanoid(m, q, v, acc, torch)
        residual = torch.trapezoid(w, dx=1 / 512) * cycles - np.pi
        residual.backward()
        return residual.item(), coeff.grad.numpy()

    def objective(x):
        coeff = torch.tensor(x, requires_grad=True)
        q, v, acc = (full * coeff.reshape(2, n)).sum(-1)
        _, tau, base, wrist, ankle = reduced.humanoid(m, q, v, acc, torch, loads=True)
        power = 2 * torch.relu(tau[:, [0, 2]] * v).sum(-1)
        loss = (
            peak(power) / 1e9
            + 0.35 * power.mean() / 4e8
            + peak(tau) / 4e7
            + peak(wrist) / (350 * G0)
            + peak(ankle) / (350 * G0)
            + 0.3 * peak(base) / (50 * G0)
            + 0.2 * peak(v) / 25
        )
        loss.backward()
        return loss.item(), coeff.grad.numpy()

    # Linear angle bounds, tested again densely after optimization.
    design = np.zeros((513, 2, 2 * n))
    design[:, 0, :n] = loop[0, :, 0].numpy()
    design[:, 1, n:] = loop[0, :, 1].numpy()
    bounds = LinearConstraint(
        design.reshape(-1, 2 * n),
        np.tile(np.deg2rad([-73, 0]), 513),
        np.tile(np.deg2rad([73, 51.5]), 513),
    )
    phase = dict(type="eq", fun=lambda x: equality(x)[0], jac=lambda x: equality(x)[1])
    seed = np.zeros(2 * n)
    seed[0], seed[n] = np.deg2rad([-55, 24])
    result = minimize(
        objective,
        seed,
        method="SLSQP",
        jac=True,
        constraints=[bounds, phase],
        options=dict(maxiter=140, ftol=1e-9),
    )
    check = continuous.basis(np.linspace(0, 1, 10001), cycles, 3, ramp)
    q, v, acc = (check * result.x.reshape(2, n)).sum(-1)
    _, tau, base, wrist, ankle = reduced.humanoid(m, q, v, acc, loads=True)
    valid = bool(
        abs(equality(result.x)[0]) < 1e-6
        and min(q[:, 1]) > -0.001
        and np.rad2deg(abs(q[:, 0])).max() < 74
        and np.rad2deg(q[:, 1]).max() < 52
    )
    return dict(
        cycles=cycles,
        ramp=ramp,
        coefficients=result.x.tolist(),
        cost=result.fun,
        valid=valid,
        converged=bool(result.success),
        peak_torque_Nm=abs(tau).max(),
        peak_power_W=(2 * np.maximum(tau[:, [0, 2]] * v, 0).sum(-1)).max(),
        peak_rate_deg_s=np.rad2deg(abs(v).max()),
        peak_wrist_g=wrist.max() / G0,
        peak_ankle_g=ankle.max() / G0,
        peak_root_g=abs(base).max() / G0,
    )


def main():
    torch.set_num_threads(1)
    m = load_model()
    trials = []
    for n in range(7, 13):
        for fraction in (0.30, 0.50, 0.80):
            trial = solve(m, n, fraction / n)
            print(
                n,
                fraction,
                trial["valid"],
                f"{trial['cost']:.3f}",
                f"{trial['peak_torque_Nm'] / 1e6:.1f} MNm",
                f"{trial['peak_wrist_g']:.1f} g",
                flush=True,
            )
            trials.append(trial)
    trials.sort(key=lambda s: (not s["valid"], s["cost"]))
    path = Path(__file__).resolve().parents[1] / "models" / "continuous.json"
    path.write_text(json.dumps(trials, indent=2) + "\n")


if __name__ == "__main__":
    main()
