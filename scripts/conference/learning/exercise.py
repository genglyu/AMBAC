"""Collect a paired simulated exercise and write a new candidate without changing any defaults."""

import argparse
import gzip
import json
from math import degrees
from pathlib import Path

from ambac.twin.control.adaptive.execution import parse
from ambac.twin.control.adaptive.features import describe
from ambac.twin.control.adaptive.ranker import VEHICLES
from ambac.twin.control.gate import digest, encode, file_digest
from ambac.twin.control.learning.bank import Bank, check_pair
from ambac.twin.control.retained import load_bank, repertoire
from scripts.conference.learning import runner
from scripts.study.adaptive_teacher import readout


def exercise(root, bank, job, scene, noise, seed):
    vehicle, initial, target, force = parse(job)
    theta = degrees((initial.inv() * target).magnitude())
    if bank.scope == "large":
        allowed = vehicle in VEHICLES and 21 <= theta <= 39 and force is None
    else:
        allowed = vehicle == "rx78" and 0.75 <= theta <= 7.5 and (force is None or 1000 <= force <= 2500)
    if not allowed:
        raise ValueError("Outside the registered training envelope")
    request = dict(request=job, seed=seed, scene=scene, noise=noise)
    key = int(digest(request)[:10], 16) + 2048
    trial = dict(**request, suite="drill", scope=bank.scope, index=key, family="exercise")
    if any(h["trial"] == digest(trial) for h in bank.history):
        raise ValueError("This exercise was already recorded")
    root.mkdir(parents=True, exist_ok=False)
    grades = runner.practice(root, trial)
    info = {}
    if check_pair(grades):
        folders = [runner.folder_at(root, trial, step, "practice") for step in (5000, 2500)]
        for f, r in zip(folders, grades, strict=True):
            if r["evidence"] != file_digest(f / "weftlark.jsonl.gz") or r["trial"] != digest(trial):
                raise ValueError("Unrelated exercise")
        report = runner.read(folders[-1] / "adaptation.json")
        obs = runner.read(folders[-1] / "observations.json")
        if report["request"] != job or digest(obs) != grades[-1]["survey_sha"]:
            raise ValueError("Unexpected trial or observations")
        info["report"] = report
        if bank.scope == "local":
            info["features"] = describe(*readout(job, obs))
        else:
            info["book"] = repertoire()
    new = bank.advance(grades, **info)
    record = new.export()
    if Bank.read(record).export() != record:
        raise ValueError("Invalid practice state")
    path = root / "candidate.json.gz"
    with path.open("xb") as f:
        f.write(gzip.compress(encode(record), mtime=0))
    result = dict(
        outcomes=[g["outcome"] for g in grades],
        physical="unknown",
        retained=len(new.entries) > len(bank.entries),
        before=bank.export()["identity"],
        after=record["identity"],
        candidate=str(path),
        trial=digest(trial),
        inputs=runner.inputs(),
        entries=len(new.entries),
    )
    runner.save(root / "exercise.json", result)
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("job", type=Path)
    p.add_argument("--scene", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--noise", type=Path)
    p.add_argument("--seed", type=int, default=0)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument("--retained", help="local, large, or a candidate JSON[.gz]")
    source.add_argument("--empty", choices=("local", "large"))
    args = p.parse_args()
    try:
        result = exercise(
            args.output,
            Bank(args.empty) if args.empty else load_bank(args.retained),
            runner.read(args.job),
            runner.read(args.scene),
            runner.read(args.noise) if args.noise else {},
            args.seed,
        )
    except (KeyError, ValueError, OSError, ArithmeticError) as exc:
        p.error(str(exc))
    print(json.dumps(result | dict(inputs=digest(result["inputs"])), indent=2))
