"""Train a local, goal-conditioned motion policy by differentiable physics.

No video, motion-capture data, cloud model, or random-action imitation.
Run with python -m ambac.train. PyTorch is only required for training.
"""

import argparse
import csv
from pathlib import Path
from time import perf_counter

import numpy as np
import torch
from torch import nn

from . import reduced, splines
from .dynamics import Plan, load_model, reference

MODELS = Path(__file__).resolve().parents[1] / "models"


def initial_polygon(platform, hybrid):
    knots = splines.KNOTS
    x = np.array([np.mean(knots[i + 1 : i + 6]) for i in range(3, splines.N - 3)])
    if platform:
        q = reference(Plan("seed", 1, 65, 95, motion="platform"), x)[0]
    else:
        q = reference(Plan("seed", 1, 28, 17) if hybrid else Plan("seed", 1, 50, 35), x)[0][:, [0, 3]]
    b, g = (q / splines.limits(platform, hybrid)).T
    fraction = np.clip(g, 0.015, 0.985)
    return np.stack([np.arctanh(b), np.log(fraction / (1 - fraction))], -1)


def rollout(policy, goals, m, platform, basis, hybrid):
    x = (goals[:, None] - 10) / 10
    logits = policy(x).reshape(len(x), splines.N - 6, 2)
    polygon = splines.decode(logits, platform, torch, hybrid)
    q, v, acc = basis[:, None] @ polygon[None]
    dynamics = reduced.platform if platform else reduced.humanoid
    if hybrid:
        w, tau, force_scale = dynamics(m, q, v, acc, xp=torch, goal=goals)
    else:
        w, tau = dynamics(m, q, v, acc, xp=torch)
    yaw = torch.cumsum((w[:, 1:] + w[:, :-1]) / 2, dim=-1) * (180 / np.pi / (w.shape[1] - 1))
    error = yaw[:, -1] - goals

    # Smooth estimates of the time bounds from torque and joint speed.
    def soft_peak(values):
        x = values.abs().flatten(1)
        norm = x.amax(dim=1, keepdim=True).detach().clamp_min(1e-5)
        return norm.squeeze(1) * ((x / norm) ** 16).mean(1).clamp_min(1e-18) ** (1 / 16)

    torque_time = soft_peak(tau / 1e5).sqrt()
    speed_time = soft_peak(v / (np.pi / 2))
    duration = torch.maximum(torque_time, speed_time)
    if hybrid:
        duration = torch.maximum(duration, torch.sqrt(torch.abs(force_scale) / 1000 + 1e-7))
    excursion = torch.maximum(torch.relu(-yaw.amin(1)), torch.relu(yaw.amax(1) - goals))
    deviation = yaw - goals[:, None] * torch.linspace(0, 1, yaw.shape[1] + 1)[1:]
    jerk_loss = ((acc[:, 1:] - acc[:, :-1]) ** 2).mean((1, 2))
    cost = (
        duration
        + (0.13 if platform else 0.18) * excursion
        + 0.003 * deviation.square().mean(1)
        + 0.0006 * jerk_loss
        + 0.03 * speed_time
    )
    if hybrid:
        reverse = torch.relu(-w).mean(1) * (180 / np.pi)
        cost = cost + 0.025 * reverse + 0.006 * torch.abs(force_scale) / duration / 1000
    return error, duration, excursion, cost


def train(name, iterations, directory, seed):
    platform, hybrid = name == "platform", name == "hybrid"
    torch.manual_seed(seed)
    torch.set_num_threads(1)
    model = load_model(platform=platform)
    policy = nn.Sequential(
        nn.Linear(1, 48), nn.Tanh(), nn.Linear(48, 48), nn.Tanh(), nn.Linear(48, 2 * (splines.N - 6))
    )
    with torch.no_grad():
        policy[-1].weight.zero_()
        policy[-1].bias.copy_(torch.tensor(initial_polygon(platform, hybrid).ravel()))
    max_goal = 15.5 if platform else 21.0
    b = torch.tensor(splines.basis(np.linspace(0, 1, 129)), dtype=torch.float32)
    optimizer = torch.optim.Adam(policy.parameters(), lr=0.003)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, iterations, eta_min=1e-5)
    validation = torch.linspace(3.0, max_goal - 0.5, 41)
    history = []
    started = perf_counter()
    for i in range(iterations + 1):
        if i % 100 == 0 or i == iterations:
            with torch.no_grad():
                err, duration, excursion, cost = rollout(policy, validation, model, platform, b, hybrid)
            history.append(
                [
                    i,
                    err.abs().mean().item(),
                    err.abs().max().item(),
                    duration.mean().item(),
                    excursion.mean().item(),
                    cost.mean().item(),
                ]
            )
            if i % 500 == 0 or i == iterations:
                print(
                    f"{name} {i:5}  MAE {history[-1][1]:.4f}°  time proxy {history[-1][3]:.2f}s"
                    f"  excursion {history[-1][4]:.2f}°  {perf_counter() - started:.1f}s",
                    flush=True,
                )
        if i == iterations:
            break
        goals = 2.75 + (max_goal - 2.75) * (torch.arange(16) + torch.rand(16)) / 16
        err, _, _, cost = rollout(policy, goals, model, platform, b, hybrid)
        # First learn a useful family, then tighten terminal accuracy.
        loss = (cost + (0.9 + 16 * (i / iterations) ** 3) * err.square()).mean()
        optimizer.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(policy.parameters(), 10.0)
        optimizer.step()
        scheduler.step()
    directory.mkdir(exist_ok=True, parents=True)
    weights = {f"w{i}": layer.weight.detach().numpy() for i, layer in enumerate(policy[::2])}
    weights.update({f"b{i}": layer.bias.detach().numpy() for i, layer in enumerate(policy[::2])})
    np.savez_compressed(directory / f"{name}.npz", **weights, seed=seed, iterations=iterations)
    with (directory / f"{name}_training.csv").open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            ["iteration", "mae_deg", "max_abs_deg", "time_proxy_s", "mean_excursion_deg", "cost"]
        )
        writer.writerows(history)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rig", choices=("humanoid", "platform", "hybrid", "all"), default="all")
    parser.add_argument("--iterations", type=int, default=9000)
    parser.add_argument("--seed", type=int, default=1729)
    parser.add_argument("--output", type=Path, default=MODELS)
    args = parser.parse_args()
    for rig in ("humanoid", "platform", "hybrid"):
        if args.rig in ("all", rig):
            train(rig, args.iterations, args.output, args.seed)
