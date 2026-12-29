"""Supervise shortlists and a continuous allocator on independent simulated practice."""

import argparse
import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from time import perf_counter

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.adaptive.adviser import WIDTHS, Adviser, decode, interface
from ambac.twin.control.adaptive.features import NAMES, approximate, describe
from ambac.twin.control.gate import digest, file_digest, series_digest
from scripts.study.adaptive_teacher import actions, readout


def read(path):
    return json.loads(path.read_text())


def split_ids(tasks):
    return {
        "task": {c["group"] for c in tasks},
        "physical": {digest(c["scene"]) for c in tasks},
        "goal": {digest(c["job"]) for c in tasks},
        "measurements": {c["seed"] for c in tasks},
    }


def disjoint(first, second):
    left, right = split_ids(first), split_ids(second)
    for key, values in left.items():
        if values.intersection(right[key]):
            raise ValueError(f"Shared training or evaluation {key}")


@dataclass
class Dataset:
    x: np.ndarray
    cost: np.ndarray
    contact: np.ndarray
    identity: str
    counts: dict


def unpack(row, root):
    folder = root / f"trial-{row['index']:05d}"
    obs = read(folder / "observations.json")
    labels = read(folder / "labels.json")
    if digest(obs) != row["observations"] or digest(labels) != row["labels"]:
        raise ValueError("Modified teaching sample")
    b, x, goal, force = readout(read(folder / "request.json"), obs)
    contact = b.fixture.contact
    if [c.name for c in actions(contact)] != [r["action"] for r in labels]:
        raise ValueError("Teacher action order mismatch")
    cost = [r["cost"] if r["outcome"] == "success" else np.inf for r in labels]
    if not np.isfinite(min(cost[:6])):
        raise ValueError("No original choice")
    return describe(b, x, goal, force), cost, contact


def dataset(folder, workers):
    plan = read(folder / "plan.json")
    trials = read(folder / "runs.json")
    conditions = plan["conditions"]
    if len(trials) != len(conditions) or any(
        r["index"] != i or r["group"] != c["group"] or r["seed"] != c["seed"]
        for i, (r, c) in enumerate(zip(trials, conditions, strict=True))
    ):
        raise ValueError("Inconsistent practice manifest")
    rows = [r for r in trials if r["outcome"] == "success"]
    if not rows:
        raise ValueError("No accepted practice")
    with ProcessPoolExecutor(workers) as pool:
        samples = list(pool.map(partial(unpack, root=folder), rows, chunksize=4))
    x, cost, contact = map(np.array, zip(*samples, strict=True))
    identity = digest(
        dict(
            population=digest(conditions),
            evidence=[(r["observations"], r["labels"]) for r in rows],
            features=series_digest(dict(x=x, cost=cost, contact=contact)),
            interface=interface(),
        )
    )
    return Dataset(x, cost, contact, identity, dict(Counter(r["outcome"] for r in trials)))


def targets(cost, mode):
    """Prefer low-cost feasible solutions. Never assign mass to a rejected action."""
    if mode != "generate":
        cost = cost[:, :6]
    low = np.min(cost, axis=1, keepdims=True)
    weight = np.exp(-(cost - low) / (0.004 * low + 0.003))
    weight /= weight.sum(axis=1, keepdims=True)
    if mode != "generate":
        return weight
    # All contacts and free bodies use the same relative positions on the grid.
    choices = actions(True)
    times = np.array([(a.slew_ticks - 16) / 8 for a in choices])
    ratios = np.array(
        [(a.energy_percent or (100 if a.allocation == "energy" else 0)) / 100 for a in choices]
    )
    margin = weight @ np.array([a.allocation == "margin" for a in choices], float)
    energy = (weight @ ratios) / np.maximum(1 - margin, 1e-10)
    return np.column_stack((weight @ times, energy, margin)).clip(0, 1)


def fit(folder, model, train, valid, *, seed, epochs):
    import torch as t

    t.set_num_threads(1)
    t.manual_seed(seed)
    dtype = t.float64
    start = perf_counter()
    avg = train.x.mean(0)
    scale = train.x.std(0)
    scale[scale < 1.0e-9] = 1.0
    x, y = [
        (
            t.as_tensor(np.clip((d.x - avg) / scale, -8, 8), dtype=dtype),
            t.as_tensor(targets(d.cost, model), dtype=dtype),
        )
        for d in (train, valid)
    ]
    width = len(NAMES)
    blocks = []
    for size in WIDTHS[model]:
        if blocks:
            blocks.append(t.nn.Tanh())
        blocks.append(t.nn.Linear(width, size, dtype=dtype))
        width = size
    net = t.nn.Sequential(*blocks)
    opt = t.optim.AdamW(net.parameters(), lr=0.012, weight_decay=0.0005)
    schedule = t.optim.lr_scheduler.CosineAnnealingLR(opt, epochs, eta_min=0.00025)
    best = None

    def loss(z, target):
        if model != "generate":
            return t.nn.functional.cross_entropy(z, target)
        err = t.nn.functional.binary_cross_entropy_with_logits(z, target, reduction="none")
        return (err[:, 0] + err[:, 1] * (1 - target[:, 2]) + 0.5 * err[:, 2]).mean()

    for epoch in range(1, epochs + 1):
        for indices in t.randperm(len(train.x)).split(192):
            value = loss(net(x[0][indices]), x[1][indices])
            opt.zero_grad()
            value.backward()
            opt.step()
        schedule.step()
        with t.no_grad():
            check = loss(net(y[0]), y[1]).item()
            if best is None or check < best[0]:
                best = (check, epoch, {k: v.detach().clone() for k, v in net.state_dict().items()})
    net.load_state_dict(best[2])
    provenance = dict(
        mode=model,
        training=train.identity,
        validation=valid.identity,
        seed=seed,
        epochs=epochs,
        train_method=file_digest(Path(__file__)),
        interface=interface(),
        torch=t.__version__,
    )
    arrays = dict(
        mean=avg,
        scale=scale,
        mode=np.array(model),
        training=np.array(digest(provenance)),
        interface=np.array(interface()),
    )
    for i in range(len(WIDTHS[model])):
        arrays[f"w{i}"] = net[i * 2].weight.detach().numpy().T.copy()
        arrays[f"b{i}"] = net[i * 2].bias.detach().numpy().copy()
    identity = series_digest(arrays)
    path = folder / f"{model}.npz"
    np.savez_compressed(path, fingerprint=identity, **arrays)
    student = Adviser.read(path)
    with t.no_grad():
        reference = net(y[0]).numpy()
    output = np.array([student.evaluate(item) for item in valid.x])
    if not np.allclose(output, reference, rtol=0, atol=1e-10):
        raise ValueError("NumPy export differs from the trained network")
    contact = valid.contact
    predicted = [decode(model, c, z) for c, z in zip(contact, output, strict=True)]
    stats = dict(synthetic=sum(v not in actions(c)[:6] for v, c in zip(predicted, contact, strict=True)))
    if model != "generate":
        stats.update(rank_summary(valid, output.argmax(1)))
    return dict(
        **provenance,
        weights=identity,
        n_parameters=sum(v.numel() for v in net.parameters()),
        bytes=path.stat().st_size,
        best_epoch=best[1],
        validation_loss=best[0],
        numpy_max_error=float(abs(output - reference).max()),
        wall_s=perf_counter() - start,
        validation_choices=stats,
    )


def rank_summary(data, index):
    baseline = data.cost[:, :6].min(1)
    chosen = data.cost[np.arange(len(data.x)), index]
    ok = np.isfinite(chosen)
    return dict(
        exact=int(sum(index == data.cost[:, :6].argmin(1))),
        admissible=int(ok.sum()),
        total=len(index),
        regret_fraction=np.percentile(chosen[ok] / baseline[ok] - 1, [50, 95, 100]).tolist()
        if ok.any()
        else [],
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--train", type=Path, required=True)
    p.add_argument("--valid", type=Path, required=True)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--epochs", type=int, default=200)
    p.add_argument("--seed", type=int, default=20271004)
    a = p.parse_args()
    if min(a.workers, a.epochs) <= 0:
        p.error("Need a positive number of epochs and workers")
    disjoint(read(a.train / "plan.json")["conditions"], read(a.valid / "plan.json")["conditions"])
    a.output.mkdir(parents=True)
    train, valid = [dataset(d, a.workers) for d in (a.train, a.valid)]
    report = dict(
        training=train.counts,
        validation=valid.counts,
        features=NAMES,
        fixed=rank_summary(valid, np.ones(len(valid.x), dtype=int)),
        local=rank_summary(valid, np.array([approximate(x).argmin() for x in valid.x])),
    )
    for i, mode in enumerate(WIDTHS):
        report[mode] = fit(a.output, mode, train, valid, seed=a.seed + i, epochs=a.epochs)
        print(mode, report[mode]["validation_choices"], flush=True)
    write(a.output / "training.json", report)


if __name__ == "__main__":
    main()
