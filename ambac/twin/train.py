"""Fit a small bank of local MLPs and save plain NumPy inference weights."""

import argparse
from time import perf_counter

import numpy as np
import torch

from .build import write
from .strategy import COUNT, DIR, PREFERENCES, SEED, STYLES, Network, unpack


def fit(x, y, split, target, *, weights=None, width=48, epochs=2000, seed=SEED):
    """One two-hidden-layer tanh network per known layout/turn class.

    Groups train independently. Neither input nor target scaling, early
    stopping or parameter fitting ever consult split 2.
    """
    t = torch
    t.set_num_threads(1)
    t.manual_seed(seed)
    start = perf_counter()
    groups, n, d = y.shape
    if x.ndim == 2:
        x = np.broadcast_to(x, (groups, *x.shape)).copy()
    assert x.shape[:2] == (groups, n)
    train, valid = [split == k for k in (0, 1)]
    mean = y[:, train].mean(1)
    std = np.maximum(y[:, train].std(1), 1.0e-5)
    dtype = t.float64
    X = t.as_tensor(x[:, train | valid], dtype=dtype)
    Y = t.as_tensor(((y - mean[:, None]) / std[:, None])[:, train | valid], dtype=dtype)
    W = t.as_tensor(np.ones(d) if weights is None else weights, dtype=dtype)
    dims = [x.shape[-1], width, width, d]
    depth = len(dims) - 1
    params = {}
    for i in range(depth):
        params[f"W{i}"] = t.nn.Parameter(
            t.randn((groups, dims[i], dims[i + 1]), dtype=dtype) * np.sqrt(1.25 / dims[i])
        )
        params[f"b{i}"] = t.nn.Parameter(t.randn((groups, 1, dims[i + 1]), dtype=dtype) * 0.08)
    opt = t.optim.AdamW(list(params.values()), lr=0.008, weight_decay=2.0e-4)
    sched = t.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs, eta_min=0.00015)
    score = np.full(groups, np.inf)
    best = {k: np.zeros(tuple(v.shape)) for k, v in params.items()}
    steps = np.zeros(groups, int)
    tr = t.as_tensor(train[train | valid])
    for epoch in range(epochs):
        z = X
        for i in range(depth):
            z = t.bmm(z, params[f"W{i}"]) + params[f"b{i}"]
            if i + 1 < depth:
                z = t.tanh(z)
        err = ((z - Y).square() * W).mean(-1)
        if not epoch % 10 or epoch + 1 == epochs:
            val = err[:, ~tr].detach().mean(-1).numpy()
            update = val < score
            if update.any():
                for k, v in params.items():
                    best[k][update] = v.detach().numpy()[update]
                steps[update] = epoch + 1
                score[update] = val[update]
        opt.zero_grad()
        err[:, tr].mean().backward()
        opt.step()
        sched.step()
    for k in best:
        if k.startswith("b"):
            best[k] = best[k][:, 0]
    np.savez(target, depth=depth, **best, avg=mean, std=std)
    return dict(
        train=int(train.sum()) * groups,
        validation=int(valid.sum()) * groups,
        test_cases=int((split == 2).sum()) * groups,
        seed=seed,
        structure=dims,
        groups=groups,
        best_epoch=steps.tolist(),
        val_weighted_error=score.tolist(),
        seconds=perf_counter() - start,
    )


def train_route(epochs):
    with np.load(DIR / "teacher.npz") as f:
        X, Y, split, metrics = (f[k] for k in ["X", "Y", "split", "metrics"])
    layers = Y.reshape(*Y.shape[:2], -1)
    W = np.tile(np.r_[np.ones(COUNT), 5.0, 5.0, 2.0], len(STYLES))
    path = DIR / "policy.npz"
    summary = fit(X, layers, split, path, epochs=epochs, weights=W)
    policy = Network(path)
    expected = metrics[:, split == 2].reshape(-1, len(STYLES), 3)
    pred = np.array([unpack(policy(g, x))[1] for g in range(len(Y)) for x in X[split == 2]])
    summary["MAE_time_fuel_work"] = np.abs(pred - expected).mean((0, 1)).tolist()
    summary["teacher_solves"] = int(np.prod(metrics.shape[:3]))
    summary["test"] = {}
    for name, w in PREFERENCES.items():
        true = w.score(expected)
        choice = np.argmin(w.score(pred), axis=1)
        regret = true[np.arange(len(true)), choice] / true.min(1) - 1
        summary["test"][name] = dict(
            match=float((choice == true.argmin(1)).mean()),
            counts=np.bincount(choice, minlength=len(STYLES)).tolist(),
            choice_regret=float(regret.mean()),
            p95=float(np.quantile(regret, 0.95)),
            default_regret=float(np.mean(true[:, 0] / true.min(1) - 1)),
        )
    write(DIR / "training.json", summary)
    print(summary, flush=True)


def train_slew(epochs):
    from .slew import TARGET

    with np.load(DIR / "slew_teacher.npz") as f:
        X, Y, split = (f[k] for k in ["X", "Y", "split"])
    summary = fit(X, Y, split, TARGET, width=56, epochs=epochs, seed=SEED + 1)
    net = Network(TARGET)
    rmse = np.sqrt(np.mean((net(0, X[split == 2]) - Y[0, split == 2]) ** 2))
    summary["rmse_angles_deg"] = float(np.rad2deg(rmse))
    write(DIR / "slew_training.json", summary)
    print(summary, flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--epochs", default=2400, type=int)
    ap.add_argument("--only", choices=["slew", "route"])
    args = ap.parse_args()
    if args.only != "slew":
        train_route(args.epochs)
    if args.only != "route":
        train_slew(args.epochs)
