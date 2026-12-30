"""Recover real hidden activations from the pre-decision sensors of the tow example."""

import argparse
from pathlib import Path
from unittest.mock import patch

import numpy as np

from ambac.twin.control.adaptive.adviser import Adviser, decode
from ambac.twin.control.adaptive.execution import adapt
from ambac.twin.control.adaptive.reconstruction import derive, measurements
from ambac.twin.control.gate import digest, file_digest
from scripts.conference.media import OUT, ROOT, pack, read

BASE = ROOT / "models/ambac-adviser"


def extract(out):
    src = BASE / "evaluation.json"
    evidence = read(src)
    trials = []
    model = Adviser.read(BASE / "generate.npz")
    params = sum(w.size + b.size for w, b in model.layers)
    if params != 2787 or evidence["replication"]["models"]["generate"] != model.record():
        raise ValueError("Different generator in evaluation")
    for name in ("tow", "push", "weak-damping"):
        scene = read(out / f"replay/response-{name}.json")
        job = scene["request"]
        vectors = []

        def store(self, x, vectors=vectors, evaluate=Adviser.evaluate):
            vectors.append(x.copy())
            return evaluate(self, x)

        with patch.object(Adviser, "evaluate", store):
            t = adapt(
                job,
                scene["scene"],
                noise=scene["noise"],
                seed=scene["seed"],
                step=scene["step_s"],
                adviser=model,
            )
        raw = measurements(t.observations, t.feedback)
        replay = derive(job, raw, adviser=model)
        if (
            len(vectors) != 1
            or replay.adviser != t.report["adviser"]
            or t.report["weftlark"]["outcome"] != "success"
        ):
            raise ValueError("Unverified example")
        first = vectors[0]
        state = np.clip((first - model.mean) / model.scale, -8, 8)
        values = [state.tolist()]
        for i, (w, b) in enumerate(model.layers):
            state = state @ w + b
            if i < 2:
                state = np.tanh(state)
            values.append(state.tolist())
        np.testing.assert_array_equal(state, replay.adviser["output"])
        proposal = decode("generate", True, state)
        if replay.selected != proposal.name or digest(first.tolist()) != replay.adviser["input"]:
            raise ValueError("Nomination changed")
        trials.append(
            dict(
                task=name,
                channels=digest(raw),
                input=replay.adviser["input"],
                layers=values,
                proposal=proposal.name,
                duration=proposal.slew_ticks,
                hold=proposal.settle_ticks,
                share=proposal.energy_percent,
                commands=replay.report()["series_sha256"],
            )
        )
    pack(
        out / "data/signals.json",
        dict(
            source=file_digest(src),
            model=model.record(),
            parameters=params,
            trials=trials,
            summary=evidence["replication"]["summary"],
            paired=evidence["replication"]["paired"]["generate"],
            timing=evidence["time"]["summary"],
        ),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=OUT)
    extract(p.parse_args().output)
