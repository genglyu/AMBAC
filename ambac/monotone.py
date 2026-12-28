"""Refine a learned wrist-jet maneuver with a no-reversal penalty."""

import json

import numpy as np
import torch
from scipy.optimize import minimize

from . import policy, reduced, splines
from .dynamics import MAX_RATE, MAX_THRUST, load_model


def polygon(x, xp=np):
    shoulder, spread = x[:7], x[7:]
    first = xp.concatenate([shoulder, shoulder[:1] * 0, -xp.flip(shoulder, [0])])
    second = xp.concatenate([spread, xp.flip(spread[:7], [0])])
    center = xp.stack([first, second], -1)
    zeros = xp.zeros_like(center[:3])
    return xp.concatenate([zeros, center, zeros], 0)


def plan(m, goal=15.0, initial=6.0):
    torch.set_num_threads(1)
    u = np.linspace(0, 1, 321)
    bs = torch.tensor(splines.basis(u))
    margin = torch.tensor(0.005 * np.sin(np.pi * u))
    cap = float(m.actuator_ctrlrange[0, 1])
    neutral = np.zeros((splines.N, 2))
    ref_time = policy.assist(m, goal, neutral, "neutral").duration

    def objective(x, penalty):
        z = torch.tensor(x, requires_grad=True)
        q, v, a = bs @ polygon(z, torch)
        w, tau, force = reduced.humanoid(m, q, v, a, xp=torch, goal=goal)
        ratio = force / (ref_time**2 * MAX_THRUST)

        def excess(y):
            return torch.relu(y).square().sum()

        loss = ratio + penalty * (
            excess(margin - w)
            + excess(tau.abs() / (ref_time**2 * cap) - ratio * 0.995)
            + excess(v.abs() / (ref_time * MAX_RATE) - ratio.clamp_min(1e-5).sqrt())
        )
        loss = loss + 2e-3 * w.square().mean() + 2e-8 * a.square().mean()
        loss.backward()
        return loss.item(), z.grad.numpy()

    start = policy.proposal(initial, False, hybrid=True)
    x = np.r_[start[3:10, 0], start[3:11, 1]]
    for weight in (0.125, 2.0, 100.0):
        result = minimize(
            objective,
            x,
            args=(weight,),
            jac=True,
            method="L-BFGS-B",
            bounds=[(-0.638, 0.638)] * 7 + [(0, 0.9)] * 8,
            options=dict(maxiter=240),
        )
        x = result.x
    # Recheck dense inter-sample velocities. Shrink the arm amplitude slightly
    # if the coarser optimization grid missed any short negative segment.
    for scale in np.linspace(1.0, 0.9, 101):
        coeffs = polygon(x) * [scale, 1]
        values = splines.path(coeffs, np.linspace(0, 1, 8001), 1, 1)
        w, _, _ = reduced.humanoid(m, *values, goal=goal)
        if w.min() >= -1e-8:
            return coeffs
    raise RuntimeError("No monotone plan found")


if __name__ == "__main__":
    model = load_model()
    poly = plan(model)
    output = policy.MODELS / "monotone.json"
    output.write_text(json.dumps(poly.tolist(), indent=2) + "\n")
    print("Monotone duration", policy.assist(model, 15, poly, "monotone").duration)
