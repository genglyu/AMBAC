"""Local training of a reversible 3-D inverse motion policy using PyTorch.

This file deliberately implements the zero-momentum kinematics independently
of mj_fullM. No motion capture, images, external data or pretrained weights.
"""

import argparse
import csv
from pathlib import Path
from time import perf_counter

import mujoco as mj
import numpy as np
import torch as t
from torch import nn

from .spatial import HIGH, LOW, NQ, grid, model

MODELS = Path(__file__).resolve().parents[1] / "models"
SCALE = np.array([8.0, 10.0, 24.0])


class Geometry:
    def __init__(self, m, dtype=t.float32):
        def tensor(array):
            return t.tensor(array, dtype=dtype)

        ids = np.array([2, 4, 6, 8])
        order = np.r_[1, ids, ids + 1]
        self.mass = tensor(m.body_mass[order, None] / 1.0e6)
        self.ix = tensor(m.body_inertia[order, 0, None] / 1.0e6)
        self.di = tensor((m.body_inertia[order, 2, None] - m.body_inertia[order, 0, None]) / 1.0e6)
        self.trunk = tensor(np.diag(m.body_inertia[1]) / 1.0e6)
        self.ix[0] = self.di[0] = 0.0
        self.origin = tensor(m.body_ipos[1])
        self.joints = tensor(m.body_pos[ids])
        self.length = tensor(-m.body_pos[ids + 1, 2, None])
        self.upper = tensor(-m.body_ipos[ids, 2, None])
        self.lower = tensor(-m.body_ipos[ids + 1, 2, None])
        self.signs = tensor(m.jnt_axis[1:].sum(axis=1))
        self.eye = t.eye(3, dtype=dtype)
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        M = np.empty((m.nv, m.nv))
        mj.mj_fullM(m, d, M)
        self.approx = tensor((M[6:, 6:] - M[6:, :6] @ np.linalg.solve(M[:6, :6], M[:6, 6:])) / 1.0e5)

    def velocity(self, q, dq):
        x = (q * self.signs).reshape(*q.shape[:-1], 4, 3)
        da, db, dc = (dq * self.signs).reshape(x.shape).unbind(-1)
        sa, sb, sc = x.sin().unbind(-1)
        ca, cb, cc = x.cos().unbind(-1)
        u = t.stack([-sa * cb, sb, -ca * cb], -1)
        v = t.stack([-ca * sc, 0.0 * sc, sa * sc], -1) + u * cc.unsqueeze(-1)
        w = t.stack([ca * db, da, -sa * db], -1)
        z = w + t.stack([sa * sb * dc, cb * dc, ca * sb * dc], -1)
        du = t.linalg.cross(w, u)
        dv = t.linalg.cross(z, v)
        blank = t.zeros_like(u[..., :1, :])
        r = t.cat(
            [
                blank + self.origin,
                self.joints + self.upper * u,
                self.joints + self.length * u + self.lower * v,
            ],
            -2,
        )
        dr = t.cat([blank, self.upper * du, self.length * du + self.lower * dv], -2)
        axis, omega = t.cat([blank, u, v], -2), t.cat([blank, w, z], -2)
        r = r - (r * self.mass).sum(-2, keepdim=True) / self.mass.sum()
        it = (self.mass * r.square()).sum((-1, -2)) + self.ix.sum()
        inertia = (
            self.trunk
            + it[..., None, None] * self.eye
            - r.transpose(-1, -2) @ (self.mass * r)
            + axis.transpose(-1, -2) @ (self.di * axis)
        )
        h = (
            self.mass * t.linalg.cross(r, dr)
            + self.ix * omega
            + self.di * (axis * omega).sum(-1, keepdim=True) * axis
        ).sum(-2)
        a, b, c = inertia.unbind(-2)
        bc = t.linalg.cross(b, c)
        inv = t.stack([bc, t.linalg.cross(c, a), t.linalg.cross(a, b)], -2)
        return -(inv * h.unsqueeze(-2)).sum(-1) / (bc * a).sum(-1, keepdim=True)


def multiply(x, y):
    a, b = x[..., :1], x[..., 1:]
    c, d = y[..., :1], y[..., 1:]
    return t.cat([a * c - (b * d).sum(-1, keepdim=True), a * d + c * b + t.linalg.cross(b, d)], -1)


def quat(rv):
    half = 0.5 * t.linalg.vector_norm(rv, dim=-1, keepdim=True)
    return t.cat([half.cos(), 0.5 * t.sinc(half / np.pi) * rv], -1)


def integrate_tensor(w):
    a, b, c = w[:, :-1:2], w[:, 1::2], w[:, 2::2]
    h = 2.0 / (w.shape[1] - 1)
    qs = quat((a + 4 * b + c) * (h / 6) + t.linalg.cross(a, c) * (h * h / 12))
    while qs.shape[1] > 1:
        k = qs.shape[1] // 2 * 2
        qs = t.cat([multiply(qs[:, :k:2], qs[:, 1:k:2]), qs[:, k:]], 1)
    return qs[:, 0]


def train(seed=1827, epochs=5200, out=MODELS):
    t.set_num_threads(1)
    t.manual_seed(seed)
    m = model()
    geo = Geometry(m)
    network = nn.Sequential(nn.Linear(3, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, NQ))
    optimizer = t.optim.Adam(network.parameters(), lr=0.005)
    schedule = t.optim.lr_scheduler.CosineAnnealingLR(optimizer, epochs, eta_min=5.0e-5)
    lo, span, scale = [t.tensor(z, dtype=t.float32) for z in (LOW, HIGH - LOW, SCALE)]
    B = t.tensor(grid(32)[:, :, :2], dtype=t.float32)

    def evaluate(goals):
        # Replacing r by -r reverses the order of the two pulses.
        poly = lo + span * network(t.stack([goals, -goals], 1)).sigmoid()
        q, dq, ddq = B[:, None] @ poly[None]
        w = geo.velocity(q, dq)
        desired = quat(t.deg2rad(goals * scale))
        actual = integrate_tensor(w)
        residual = 2 * 180 / np.pi * (desired - actual)
        error = t.linalg.vector_norm(residual, dim=-1)
        # Loads at the straight pose are a training surrogate only. Exact
        # moving inertias and control limits are checked in the planner.
        estimate = ddq @ geo.approx
        time_cost = estimate.flatten(1).abs().amax(1).clamp_min(0.01).sqrt()
        work = (estimate * dq).relu().sum(-1).mean(-1) / time_cost.square()
        effort = (
            time_cost + 0.4 * work + 0.25 * w.square().mean((1, 2)) + 0.2 * poly.square().mean((1, 2))
        )
        return error, effort

    def directions(n):
        x = t.randn(n, 3)
        return x / t.linalg.vector_norm(x, dim=-1, keepdim=True)

    held = directions(192) * (0.15 + 0.85 * t.rand(192, 1))
    log = []
    t0 = perf_counter()
    for i in range(epochs + 1):
        if i % 100 == 0 or i == epochs:
            with t.no_grad():
                err, cost = evaluate(held)
                log.append((i, err.mean().item(), err.max().item(), cost.mean().item()))
                if i % 500 == 0 or i == epochs:
                    print(
                        f"{i:5}    MAE {log[-1][1]:.4f}°    max {log[-1][2]:.4f}°    "
                        f"proxy {log[-1][3]:.2f}    {perf_counter() - t0:.1f}s",
                        flush=True,
                    )
        if i == epochs:
            break
        goals = directions(32) * (0.12 + 0.88 * t.rand(32, 1)) * min(1.0, 0.45 + 2.4 * i / epochs)
        error, effort = evaluate(goals)
        loss = ((1.0 + 6 * (i / epochs) ** 4) * error.square() + 0.6 * effort).mean()
        optimizer.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(network.parameters(), 5.0)
        optimizer.step()
        schedule.step()
    out.mkdir(parents=True, exist_ok=True)
    weights = {f"w{i}": layer.weight.detach().numpy() for i, layer in enumerate(network[::2])}
    weights.update({f"b{i}": layer.bias.detach().numpy() for i, layer in enumerate(network[::2])})
    np.savez_compressed(out / "spatial.npz", **weights, scale=SCALE, seed=seed, iterations=epochs)
    with (out / "spatial_training.csv").open("w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["iteration", "raw_mae_deg", "raw_max_deg", "effort_proxy"])
        wr.writerows(log)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=1827)
    parser.add_argument("--epochs", type=int, default=5200)
    parser.add_argument("--out", type=Path, default=MODELS)
    train(**vars(parser.parse_args()))
