"""Paired finite self-model review. Keep execution truth out of reconstruction."""

import argparse
import json
from collections import Counter
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np

from ambac.twin import ROOT
from ambac.twin.build import write
from ambac.twin.control.adaptive.common import binding, inspect_grid, reader
from ambac.twin.control.adaptive.execution import adapt
from ambac.twin.control.adaptive.identify import InsufficientEvidence
from ambac.twin.control.gate import digest, file_digest, record_rejection, replay, runtime
from scripts.study.adaptive_reconstruction import audit


def example(key):
    return json.loads((ROOT / "examples/weftlark" / (key + ".json")).read_bytes())


def cases():
    for vehicle in ("rx78", "zaku", "ball", "zeong", "oggo"):
        job = example("adapt")
        job["state"]["vehicle"] = vehicle
        yield "loss-" + vehicle, job, example("optical_loss.scene"), {}
    for key in ("rigid", "tow", "push", "replan"):
        job = {"rigid": "adapt", "replan": "replan"}.get(key, "force")
        options = dict(seed=1797, noise=example("noisy")) if key == "replan" else {}
        yield key, example(job), example(key + ".scene"), options
    for name, target in [("wide", [15, -7, 9]), ("boundary", [18, 0, 0])]:
        job = example("adapt")
        job["goal"]["relative_rotvec_deg"] = target
        yield name, job, example("rigid.scene"), {}
    yield "occluded", example("force"), example("tow.scene"), {"occluded": ["object"]}


def trial(folder, job, scene, options, step, mode):
    start = perf_counter()
    try:
        run = adapt(job, scene, **options, step=step, common=mode == "common")
    except InsufficientEvidence as exc:
        elapsed = perf_counter() - start
        path = record_rejection(folder, exc, job)
        summary = replay(path)
        plans = [exc.review] if hasattr(exc, "review") else []
        extra = dict(reason=str(exc))
    else:
        elapsed = perf_counter() - start
        run.save(folder)
        path = folder
        summary = replay(folder)
        plans = [run.plan, *run.plan["replans"]]
        report = run.report
        extra = dict(
            first=report["selected"],
            last=report["completed_with"],
            replans=[entry["trigger"] for entry in report["replans"]],
            probe_sha256=digest(run.observations),
            frame_to_advice_ms=report["frame_to_advice_ms"],
            decision_ms=report["total_decision_ms"],
            metrics=summary["assessment"]["metrics"],
        )
    row = dict(
        method=mode,
        step_s=step,
        outcome=summary["outcome"],
        run=summary["run"],
        evidence=file_digest(path / "weftlark.jsonl.gz"),
        wall_ms=1000 * elapsed,
        writes=summary["writes"],
        physical_outcome=summary["physical_outcome"],
        **extra,
    )
    rebuilt = audit((folder, row), memory=None)
    row["verified_commands"] = rebuilt.get("commands")
    row["reviews"] = []
    for plan in plans:
        item = dict(
            branches=len(plan["predictions"]), forecast_ms=plan["forecast_ms"], selected=plan["selected"]
        )
        if "self_model" in plan:
            query = plan["packets"][0]["query"]
            group = inspect_grid(plan, query)["groups"][0]
            item.update(group, grades=dict(Counter(plan["self_model"]["grades"])))
            if "before_revision" in plan["method"]:
                item["prior"] = plan["method"]["before_revision"]["answer"]["decision"]
        row["reviews"].append(item)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    header = dict(
        receiver=file_digest(runtime()),
        self_model=binding(),
        abstraction=file_digest(reader("abstraction")),
        mujoco=mujoco.__version__,
        numpy=np.__version__,
        fleet=file_digest(ROOT / "models/fleet.json"),
    )
    write(args.out / "inputs.json", header)
    rows = []
    for name, job, scene, options in cases():
        for step in (0.005, 0.0025):
            pair = args.out / f"{name}-{round(step * 1e6)}"
            for mode in ("single", "common"):
                row = trial(pair / mode, job, scene, options, step, mode)
                row.update(
                    case=name, seed=options.get("seed", 0), input_sha256=digest([job, scene, options])
                )
                rows.append(row)
                write(pair / (mode + ".json"), row)
                print(name, step, mode, row["outcome"], row.get("last", row.get("reason")), flush=True)
            a, b = rows[-2:]
            if "probe_sha256" in a and "probe_sha256" in b and a["probe_sha256"] != b["probe_sha256"]:
                raise ValueError("Unpaired initial sensor evidence")
    write(args.out / "runs.json", rows)


if __name__ == "__main__":
    main()
