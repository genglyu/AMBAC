"""Acquire and re-derive fresh paired Weftlark trials. Private scene lives here, never in learned data."""

import argparse
import json
import os
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np
import scipy

from ambac.twin.control import adaptive
from ambac.twin.control.adaptive.adviser import Adviser
from ambac.twin.control.adaptive.execution import adapt
from ambac.twin.control.gate import ControlError, digest, file_digest, record_rejection, replay
from scripts.conference import optical, rollouts
from scripts.conference.learning import tasks
from scripts.conference.media import ROOT
from scripts.study.adaptive_reconstruction import audit


def read(f):
    return json.loads(f.read_text())


def save(f, data):
    f.parent.mkdir(parents=True, exist_ok=True)
    tmp = f.with_suffix(".part")
    tmp.write_text(
        json.dumps(data, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(",", ":"))
    )
    tmp.replace(f)


@lru_cache(maxsize=1)
def inputs():
    src = Path(adaptive.__file__).parent
    paths = [
        *src.glob("*.py"),
        *(src.parent / n for n in ["session.py", "packet.py", "gate.py", "records.py"]),
        optical.BOOK,
        optical.STROKES,
        optical.NOISE,
        Path(__file__),
        Path(tasks.__file__),
        *(
            ROOT / "scripts/study" / n
            for n in ["adaptive_reconstruction.py", "adaptive_control.py", "adaptive_teacher.py"]
        ),
    ]
    return dict(
        code={str(f.relative_to(ROOT)): file_digest(f) for f in sorted(paths)},
        receiver=file_digest(Path(os.environ["WEFTLARK_REPLAY"])),
        runtime=dict(mujoco=mujoco.__version__, numpy=np.__version__, scipy=scipy.__version__),
        design=digest(list(tasks.design().values())),
    )


def folder_at(root, case, step, mode):
    where = root / case["suite"] / case["scope"] / f"{case['index']:04d}"
    return where / f"{step}-{mode}"


def clean(trial):
    r = trial.report
    m = r["weftlark"]["assessment"]
    a = r["adviser"] or {}
    e = r["estimate"]
    return dict(
        survey_sha=trial.plan["snapshot"]["observations"],
        estimate_sha=digest(trial.plan["snapshot"]["estimate"]),
        excitation_sha=digest(r["excitation"]),
        response_sha=digest(r["response"]),
        interaction=e["interaction"],
        missing=e["missing"],
        part=e["part"],
        estimate_kg=e["payload_kg"],
        loss_fraction=e["loss_fraction"],
        stiffness=e.get("stiffness_N_m"),
        damping=e.get("damping_Ns_m"),
        first=r["selected"],
        last=r["completed_with"],
        source=a.get("direction"),
        lookups=[v["direction"] for v in a.get("lookups", [])],
        candidate=a.get("candidate"),
        ranking=a.get("ranking"),
        metrics=m["metrics"],
        failed=m["failed"],
        forecasts=r["forecasts"],
        unique_shapes=trial.plan.get("unique_shapes"),
        shared=len(trial.plan.get("reused", [])),
        proposal_ms=r["proposal_ms"],
        total_ms=r["total_decision_ms"],
        forecast_ms=r["forecast_ms"],
        revisions=len(r["replans"]),
        updates=sum(bool(v["updated"]) for v in r["load_reviews"]),
        scores=[
            dict(action=row["candidate"], outcome=row["outcome"], cost=row.get("cost"))
            for row in trial.plan["predictions"]
        ],
    )


def trial_at(root, case, step, mode, adviser):
    exact = inputs()
    folder = folder_at(root, case, step, mode)
    file = folder / "proof.json"
    context = dict(
        inputs=digest(exact),
        trial=digest(case),
        scope=case["scope"],
        index=case["index"],
        suite=case["suite"],
        step_us=step,
        mode=mode,
        adviser_sha=digest(adviser.record()) if adviser else None,
    )
    if file.is_file():
        row = read(file)
        if not context.items() <= row.items():
            raise ValueError("Inputs changed during re-entry")
        return row
    try:
        result = adapt(
            case["request"],
            case["scene"],
            step=step / 1e6,
            seed=case["seed"],
            noise=case["noise"],
            adviser=adviser,
            reference=mode == "nominal",
        )
    except ControlError as exc:
        if not hasattr(exc, "execution"):
            raise
        proof = exc.execution.summary
        if proof["outcome"] != "unknown":
            raise ValueError("No acceptance is allowed for an incomplete execution") from exc
        path = record_rejection(folder, exc, case["request"])
        data = dict(reason=str(exc), rejections=optical.describe(exc))
    else:
        result.save(folder)
        path = folder
        proof = result.report["weftlark"]
        data = clean(result)
    if (
        proof["physical_outcome"] != "unknown"
        or proof["writes"] != proof["acknowledgements"]
        or replay(path, Path(os.environ["WEFTLARK_REPLAY"])) != proof
    ):
        raise ValueError("Missing or mismatched simulation receipt")
    evidence = file_digest(path / "weftlark.jsonl.gz")
    status = dict(
        run=proof["run"], outcome=proof["outcome"], method=mode, evidence=evidence, with_memory=False
    )
    rebuilt = audit((folder, status), memory=None, adviser=adviser)
    if rebuilt["reconstructed"] != (status["outcome"] != "unknown"):
        raise ValueError("Sensor-only reconstruction failed")
    record = dict(
        **context,
        run=proof["run"],
        outcome=proof["outcome"],
        evidence=evidence,
        events=proof["events"],
        writes=proof["writes"],
        receipt=proof["physical_outcome"],
        rebuilt=rebuilt["reconstructed"],
        **data,
    )
    save(file, record)
    return record


def practice(root, case):
    adviser = rollouts.guide("shared") if case["scope"] == "large" else None
    return [trial_at(root, case, step, "practice", adviser) for step in (5000, 2500)]


def baseline(scope, mode):
    if mode in ("nominal", "six"):
        return None
    if scope == "local":
        return Adviser.read(mode)
    if mode == "closest":
        return rollouts.guide("shared")
    raise ValueError("Unknown branch")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--part", nargs=2, metavar=("INDEX", "COUNT"), type=int, default=(0, 1))
    parser.add_argument("--limit", type=int)
    args = parser.parse_args()
    args.root.mkdir(parents=True, exist_ok=True)
    offset, stride = args.part
    if offset == 0:
        save(args.root / "inputs.json", inputs())
    for key, case in tasks.design().items():
        if (
            key[0] != "drill"
            or key[2] % stride != offset
            or args.limit is not None
            and key[2] >= args.limit
        ):
            continue
        result = practice(args.root, case)
        print(*key, *(item["outcome"] for item in result), flush=True)
