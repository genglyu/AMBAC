"""Measure the entire local controller call in paired sensor replays.

For each complete trajectory feed both implementations the same estimates
in time order, with all geometry sampled in both. The clock excludes loading,
observation filtering, disclosure to the platform and the plant step.
"""

import argparse
import platform
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path
from time import perf_counter_ns
from types import MethodType
from unittest.mock import patch

import mujoco as mj
import numpy as np

from ambac.twin.control.adaptive import reconstruction
from ambac.twin.control.adaptive.body import STEP
from ambac.twin.control.adaptive.path import Motion
from ambac.twin.control.gate import digest, file_digest, series_digest
from scripts.conference import optical, sampling, sampling_summary
from scripts.conference.media import OUT, ROOT, pack, read

SEED = 20280704
MODES = {"loaded": "checked", "cargo": "interior", "transfer": "checked"}


def all_gradients(self, q, cutoff=None):
    """Match the former unfiltered contact loop; callers apply their own cutoffs."""
    m, d = self.model, self.data
    d.qpos[7:] = q
    mj.mj_fwdPosition(m, d)
    jac = self.jac
    for c in d.contact:
        a, b = m.geom_bodyid[c.geom]
        mj.mj_jac(m, d, jac, None, c.pos, b)
        row = c.frame[:3] @ jac[:, 6:]
        mj.mj_jac(m, d, jac, None, c.pos, a)
        row -= c.frame[:3] @ jac[:, 6:]
        if row @ row > 1e-10:
            yield c.dist, row


class Pair:
    def __init__(self, body, state, target, choice, *, force, factory, seed, log):
        if not isinstance(choice, Motion) or not choice.interleave or not choice.anticipate:
            raise ValueError("Unmatched servo variant")
        self.controls = [
            factory(body.replica(step=STEP), state, target, choice, force=force) for _ in range(2)
        ]
        guard = self.controls[0].guard
        guard.geometry = MethodType(all_gradients, guard)
        self.rng = np.random.default_rng(seed)
        self.log = log
        self.last_review = None

    def action(self, i, x):
        # Both retain their own changing path, error history, and private predictor.
        order = int(self.rng.integers(2))
        out = [None, None]
        elapsed = [0, 0]
        for j in (order, 1 - order):
            servo = self.controls[j]
            start = perf_counter_ns()
            out[j] = servo.action(i, x)
            elapsed[j] = perf_counter_ns() - start
        a, b = self.controls
        if not np.array_equal(*out) or a.last_review != b.last_review:
            raise ValueError(f"Changed command or revision at tick {i}")
        self.last_review = a.last_review
        if self.last_review is not None:
            self.log.append(dict(tick=i, first=order, ns=elapsed, review=digest(self.last_review)))
        return out[1]


def source():
    files = [
        Path(__file__),
        Path(sampling.__file__),
        optical.BOOK,
        optical.STROKES,
        OUT / "data/sampling.json",
    ]
    files.extend(
        ROOT / "ambac/twin/control/adaptive" / (k + ".py")
        for k in (*optical.SOURCES, "neighbour", "ranker")
    )
    return {p.name: file_digest(p) for p in files}


def tasks():
    for suite, mode in MODES.items():
        rec = sampling_summary.read_record(suite)
        for r in rec["results"]:
            if r["mode"] != mode or r["outcome"] == "unknown":
                continue
            yield suite, r


def item(suite, r):
    k = f"{suite}/{r['case']:03d}-{r['step_us']}-{r['mode']}"
    return dict(
        name=k,
        vehicle=r["vehicle"],
        streams=r["channels"],
        commands=r["rebuilt"],
        seed=SEED + list(MODES).index(suite) * 1000 + 2 * r["case"] + int(r["step_us"] == 2500),
        writes=r["writes"],
        outcome=r["outcome"],
    )


def one(work, *, root, dest, header):
    suite, r = work
    row = item(suite, r)
    k = row["name"]
    dest = dest / (k + ".json")
    if dest.exists():
        found = read(dest)
        if any(found[name] != v for name, v in row.items()) or found["setup"] != header:
            raise ValueError("Different timing run")
        return found
    job, raw = reconstruction.load_channels(root / k)
    if digest([job, raw]) != row["streams"]:
        raise ValueError("Unmatched original sensor channels")
    log = []
    factory = partial(Pair, factory=reconstruction.controller_for, seed=row["seed"], log=log)
    with patch.object(reconstruction, "controller_for", factory):
        x = reconstruction.derive(job, raw, adviser=sampling.guide(r["mode"]))
    reviews = [{k: v for k, v in q.items() if k != "wall_ms"} for q in r["previews"]]
    if (
        x.previews != reviews
        or series_digest(x.arrays) != row["commands"]
        or len(x.arrays["at_ns"]) != row["writes"]
    ):
        raise ValueError("Timing replay changed a command or a forecast")
    row.update(setup=header, paired=log)
    stage = dest.with_suffix(".pending")
    pack(stage, row)
    stage.replace(dest)
    print(k, [np.round(np.array(p["ns"]) / 1e6, 1).tolist() for p in log], flush=True)
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("destination", type=Path)
    p.add_argument("--workers", type=int, default=1)
    args = p.parse_args()
    head = dict(
        inputs=source(),
        workers=args.workers,
        seed=SEED,
        engine=mj.__version__,
        numpy=np.__version__,
        python=platform.python_version(),
    )
    process = partial(one, root=args.root, dest=args.destination, header=digest(head))
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(process, list(tasks())))
    pack(args.destination / "study.json", head | dict(results=rows))
    print(len(rows))


if __name__ == "__main__":
    main()
