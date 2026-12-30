"""Train the orderer from fixed public rollout labels, splitting whole tasks."""

import argparse
import gzip
import json
from hashlib import sha256
from pathlib import Path

import numpy as np
from scipy.special import expit

from ambac.twin.control.adaptive import ranker
from ambac.twin.control.gate import digest, file_digest
from scripts.conference import prior_training
from scripts.conference.media import OUT, pack, read

DATA = OUT / "data"
LABELS = DATA / "ranking/practice.json.gz"
MODEL = DATA / "orderer.json"
DUE = DATA / "deadline.json"
SEED = 20280510
NTRAIN = 480
STEPS = 440
RATE = 0.012
PENALTY = 0.0006
TIME_LOSS = 0.50


def matrix(study):
    header = {k: v for k, v in study.items() if k != "results"}
    batch = digest(header)
    lib = prior_training.book()
    if header["seed"] != prior_training.SEED:
        raise ValueError("Mismatched training population")
    for path in (
        prior_training.optical.STROKES,
        prior_training.optical.BOOK,
        Path(prior_training.__file__),
    ):
        if header["inputs"][path.name] != file_digest(path):
            raise ValueError("Different practice inputs")
    inputs, labels = [], []
    for sample, item in zip(prior_training.settings(), study["results"], strict=True):
        if item["sample"] != sample or item["inputs"] != batch:
            raise ValueError("Missing or reordered single-arm practice")
        scene = sample["model"]
        side = next(iter(scene["limbs"]))
        body = sample["vehicle"]
        options = item["trials"]
        u = np.asarray(sample["direction"])
        scores = prior_training.DIRECTIONS @ u
        valid = {i for vehicle, broken, i, *_ in lib.strokes if vehicle == body and broken == side}
        first = int(np.argmax(scores))
        all_indices = [first] + [
            int(k) for k in np.argsort(-scores, kind="stable") if k != first and k in valid
        ][:4]
        if [r["index"] for r in options] != all_indices or len(all_indices) != 5:
            raise ValueError("Inconsistent candidate order")
        row = []
        for r in options:
            ok = any(q["outcome"] == "success" for q in r["reviews"])
            if (
                ok != r["accepted"]
                or ok != ("cutoff_s" in r)
                or not 0 < r.get("cutoff_s", 90) <= 90.00001
            ):
                raise ValueError("Inconsistent training label")
            row.append([float(ok), r.get("cutoff_s", 0) / 90])
        inputs.append(
            ranker.features(
                lib.strokes,
                body,
                side,
                scene.get("loss", {}).get("fraction", 0),
                scene.get("attachment", {}).get("mass_kg", 0),
                u,
                all_indices,
            )
        )
        labels.append(row)
    return np.stack(inputs), np.asarray(labels)


def objective(x, y, w, *, deadline=False):
    """Feasibility and conditional timing. Both variants share the same features and examples."""
    h = np.tanh(x @ w["W"] + w["b"])
    z = h @ w["V"] + w["c"]
    p = expit(z)
    ok = y[:, 0]
    n = len(ok)
    positive = max(1, ok.sum())
    loss = (np.logaddexp(0, z[:, 0]) - ok * z[:, 0]).mean()

    g = p - y
    g[:, 0] /= n
    if deadline:
        # No duration label on an infeasible branch. Train P(T <= 18 | feasible).
        on_time = y[:, 1] * 90 <= 18 + 1e-8
        loss += TIME_LOSS * np.sum(ok * (np.logaddexp(0, z[:, 1]) - on_time * z[:, 1])) / positive
        g[:, 1] = TIME_LOSS / positive * ok * (p[:, 1] - on_time)
    else:
        loss += TIME_LOSS * np.sum(ok * (p[:, 1] - y[:, 1]) ** 2) / positive
        g[:, 1] *= (2 * TIME_LOSS / positive) * ok * p[:, 1] * (1 - p[:, 1])
    dh = (g @ w["V"].T) * (1 - h * h)
    grad = dict(W=x.T @ dh, b=dh.sum(0), V=h.T @ g, c=g.sum(0))
    for k in ("W", "V"):
        loss += 0.5 * PENALTY * np.sum(w[k] ** 2)
        grad[k] += PENALTY * w[k]
    return float(loss), grad


def fit(a, y, *, deadline=False):
    x = a[:NTRAIN].reshape(-1, ranker.INPUTS)
    y = y[:NTRAIN].reshape(-1, 2)
    mean = x.mean(0)
    scale = np.maximum(0.02, x.std(0))
    x = (x - mean) / scale
    rng = np.random.default_rng(SEED)
    w = {
        k: rng.normal(size=shape) / np.sqrt(shape[0]) if len(shape) == 2 else np.zeros(shape)
        for k, shape in ranker.SHAPES.items()
        if k not in ("mean", "scale")
    }
    m = {k: np.zeros_like(v) for k, v in w.items()}
    v = {k: np.zeros_like(u) for k, u in w.items()}
    losses = []
    for i in range(1, STEPS + 1):
        loss, gradient = objective(x, y, w, deadline=deadline)
        if i == 1 or i % 20 == 0:
            losses.append([i, loss])
        for key, g in gradient.items():
            m[key] = 0.9 * m[key] + 0.1 * g
            v[key] = 0.999 * v[key] + 0.001 * g * g
            w[key] -= RATE * m[key] / (1 - 0.9**i) / (np.sqrt(v[key] / (1 - 0.999**i)) + 1e-8)
    return dict(**w, mean=mean, scale=scale), losses


def held_out(w, a, y, *, deadline=False):
    x = a[NTRAIN:]
    z = y[NTRAIN:]
    p = ranker.evaluate(w, x.reshape(-1, ranker.INPUTS))
    q = ranker.priority(p, deadline=deadline).reshape(len(x), -1)

    def count(order):
        good = np.take_along_axis(z[:, :, 0], order, axis=1).astype(bool)
        times = np.take_along_axis(z[:, :, 1] * 90, order, axis=1)
        start = np.argmax(good, axis=1)
        found = good.any(axis=1)
        duration = times[np.arange(len(good)), start][found]
        return dict(
            top1=int(good[:, 0].sum()),
            top2=int(good[:, :2].any(axis=1).sum()),
            successful=int(found.sum()),
            timely=int((duration <= 18 + 1e-8).sum()),
            lookups=int(np.where(found, start + 1, 5).sum()),
            median_s=float(np.median(duration)),
        )

    return dict(
        tasks=len(x),
        positive=int(z[:, :, 0].sum()),
        nearest=count(np.broadcast_to(np.arange(5), q.shape)),
        ordered=count(np.argsort(-np.round(q, 8), axis=1, kind="stable")),
        brier=float(np.mean((p[:, 0] - z[:, :, 0].ravel()) ** 2)),
    )


def make(record, *, deadline=False):
    a, y = matrix(record)
    params, losses = fit(a, y, deadline=deadline)
    context = dict(
        data=digest(record),
        seed=SEED,
        count=NTRAIN,
        model="24-tanh-24-sigmoid-2",
        epochs=STEPS,
        rate=RATE,
        l2=PENALTY,
        time_loss=TIME_LOSS,
        time_weight=ranker.TIME_WEIGHT,
        inputs={p.name: file_digest(p) for p in [Path(__file__), Path(ranker.__file__)]},
    )
    if deadline:
        del context["time_weight"]
        context.update(deadline_s=18, bonus=ranker.DEADLINE_BONUS)
    weights = {k: p.tolist() for k, p in params.items()}
    model = dict(
        schema=ranker.DEADLINE_SCHEMA if deadline else ranker.SCHEMA,
        training=digest(context),
        practice=prior_training.book().practice,
        weights=weights,
    )
    stats = dict(
        context=context,
        parameters=sum(v.size for v in params.values()) - 2 * ranker.INPUTS,
        normalization=2 * ranker.INPUTS,
        model=digest(model),
        losses=losses,
        held_out=held_out(params, a, y, deadline=deadline),
    )
    return model, stats


def archive(src, out, *, deadline=False):
    record = json.loads(gzip.decompress(src.read_bytes())) if src.suffix == ".gz" else read(src)
    model, stats = make(record, deadline=deadline)
    blob = gzip.compress(json.dumps(record, separators=(",", ":"), allow_nan=False).encode(), mtime=0)
    p = out / "ranking/practice.json.gz"
    p.parent.mkdir(exist_ok=True, parents=True)
    if p.exists():
        if json.loads(gzip.decompress(p.read_bytes())) != record:
            raise ValueError("Another practice population is already present")
        blob = p.read_bytes()
    else:
        p.write_bytes(blob)
    model_name = "deadline" if deadline else "orderer"
    pack(out / (model_name + ".json"), model)
    pack(out / ("training_" + model_name + ".json"), stats | dict(sha256=sha256(blob).hexdigest()))
    print(stats["held_out"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("study", type=Path)
    p.add_argument("--output", type=Path, default=DATA)
    p.add_argument("--deadline", action="store_true")
    args = p.parse_args()
    archive(args.study, args.output, deadline=args.deadline)


if __name__ == "__main__":
    main()
