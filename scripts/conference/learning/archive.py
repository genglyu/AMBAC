"""Export evidence after execution. This module can see scene labels and is never a policy input."""

import gzip
import json
from itertools import chain
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import digest, encode, file_digest
from ambac.twin.control.learning.bank import Bank
from ambac.twin.control.learning.short import FeedbackPrior
from scripts.conference.learning import evaluate, runner, tasks
from scripts.conference.learning.retain import retain

STEPS = (5000, 2500)
SCHEMA = "ambac.study.retention.1"


def store(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(gzip.compress(encode(data), compresslevel=9, mtime=0))
    return file_digest(path)


def unpack(path):
    return json.loads(gzip.decompress(path.read_bytes()))


def outcomes(rows):
    if len(rows) != 2 or [r["step_us"] for r in rows] != list(STEPS):
        raise ValueError("Require two registered step sizes")
    status = {r["outcome"] for r in rows}
    if not status <= {"unknown", "failure", "success"}:
        raise ValueError("Unregistered outcome")
    if "failure" in status:
        return "failure"
    return "success" if status == {"success"} else "unknown"


def times(rows):
    """Only the slower successful duration can score, including trial and handover time."""
    if outcomes(rows) != "success":
        return None
    values = [r["metrics"]["cutoff_s"] for r in rows]
    if not all(np.isfinite(v) and 0 < v <= 90.00001 for v in values):
        raise ValueError("Nonphysical time")
    return round(max(values), 6)


def metadata(folder, row, bank):
    """Check original observations, then read the independent trajectory for COM scoring."""
    a = runner.read(folder / "adaptation.json")
    proof = a["weftlark"]
    estimate = a["estimate"]
    survey = runner.read(folder / "observations.json")
    if (
        row["survey_sha"] != digest(survey)
        or row["first"] != a["selected"]
        or row["last"] != a["completed_with"]
        or row["estimate_sha"] != digest({k: v for k, v in estimate.items() if k != "fit_ms"})
        or row["run"] != proof["run"]
        or row["metrics"] != proof["assessment"]["metrics"]
        or row["failed"] != proof["assessment"]["failed"]
        or row["outcome"] != proof["outcome"]
        or row["writes"] != proof["writes"]
        or proof["acknowledgements"] != row["writes"]
        or row["receipt"] != proof["physical_outcome"]
        or proof["series_sha256"] is None
    ):
        raise ValueError("Unexpected measurements or controller result")
    with np.load(folder / "trace.npz", allow_pickle=False) as z:
        t = z["t"]
        loc = int(np.argmin(abs(t - estimate["com_time_s"])))
        if abs(t[loc] - estimate["com_time_s"]) > 1e-8 or abs(t[-1] - row["metrics"]["end_s"]) > 1e-7:
            raise ValueError("Incorrect observation time")
        com = z["com"][loc]
        miss = np.linalg.norm(com - np.asarray(estimate["system_com_world_m"]))
    info = a["adviser"] or {}
    extra = dict(
        series=proof["series_sha256"],
        com_error_mm=float(1000 * miss),
        com_time_s=float(t[loc]),
        loss_kg=estimate["loss_kg"],
        latest=a["final_estimate"],
        applied=info.get("applied"),
        gain=info.get("gain"),
        survey_frames=len(survey["frames"]) if "frames" in survey else None,
    )
    if "offsets_rad" in info:
        matches = {m["direction"]: m["example"] for m in (row["ranking"] or {}).get("matches", [])}
        if row["mode"] == "transfer" and info.get("periodic") and row["source"] in matches:
            body = a["request"]["state"]["vehicle"]
            examples = [e for e in bank.entries if e["name"] == body]
            prior = examples[matches[row["source"]]]
            code = body, prior["side"], prior["direction"]
            layout = next(s[-1] for s in runner.rollouts.guide("shared").strokes if s[:3] == code)
            diff = np.asarray(info["offsets_rad"]) - layout @ prior["coefficients"]
            extra["offset_change_rad"] = float(abs(diff).max())
        extra.update(
            before=info["before"],
            path=digest(info["offsets_rad"]),
            corrections=info["corrections"],
            periodic=info["periodic"],
        )
    return extra


def check(row, trial, definition):
    if (
        row["trial"] != digest(trial)
        or any(row[k] != trial[k] for k in ("index", "scope", "suite"))
        or row["inputs"] != definition
        or row["receipt"] != "unknown"
        or row["events"] < 1
        or row["writes"] < 0
        or len(row["evidence"]) != 64
        or row["rebuilt"] != (row["outcome"] != "unknown")
    ):
        raise ValueError("Unmatched or missing result")
    if row["rebuilt"]:
        if (row["outcome"] == "success") == bool(row["failed"]):
            raise ValueError("Inconsistent assessment")
        if row["metrics"]["cutoff_s"] <= 0 or not row["scores"] or row["writes"] == 0:
            raise ValueError("Incomplete assessment")
    elif "metrics" in row or not row["reason"]:
        raise ValueError("Unknown scored as executed")


def collect(root, case, definition, bank, prior):
    methods = evaluate.METHODS[case["scope"]]
    samples = {}
    for name in ["practice"] if case["suite"] == "drill" else tasks.order(case["index"], methods):
        if name == "practice":
            adviser = runner.rollouts.guide("shared") if bank.scope == "large" else None
        else:
            adviser = evaluate.prepare(bank, case, name, prior)
        rows = samples[name] = []
        for step in STEPS:
            folder = runner.folder_at(root, case, step, name)
            r = runner.read(folder / "proof.json")
            check(r, case, definition)
            if (
                r["mode"] != name
                or r["step_us"] != step
                or r["adviser_sha"] != (digest(adviser.record()) if adviser else None)
            ):
                raise ValueError("Different decision input")
            path = folder if r["rebuilt"] else folder / "rejected" / r["run"]
            if file_digest(path / "weftlark.jsonl.gz") != r["evidence"]:
                raise ValueError("Different replay")
            if r["rebuilt"]:
                r.update(metadata(folder, r, bank))
            rows.append(r)
        times(rows)
    for substep in zip(*samples.values(), strict=True):
        evaluate.same_input(substep)
    return dict(task=case, runs=samples)


def verify(items, expected, definition):
    if len(items) != len(expected):
        raise ValueError("Incomplete suite")
    runs, observations = set(), set()
    for row, task in zip(items, expected, strict=True):
        methods = ("practice",) if task["suite"] == "drill" else evaluate.METHODS[task["scope"]]
        if row["task"] != task or set(row["runs"]) != set(methods):
            raise ValueError("Changed task or missing alternative")
        for tag, group in row["runs"].items():
            times(group)
            for r in group:
                check(r, task, definition)
                if r["mode"] != tag or r["run"] in runs or r["evidence"] in observations:
                    raise ValueError("Duplicate or mismatched run")
                runs.add(r["run"])
                observations.add(r["evidence"])
        for rows in zip(*row["runs"].values(), strict=True):
            evaluate.same_input(rows)


def entries(items):
    return chain.from_iterable(group for row in items for group in row["runs"].values())


def export(root: Path, dest: Path, scope: str):
    if scope not in evaluate.METHODS:
        raise ValueError("Unknown suite")
    state = runner.read(root / f"memory-{scope}.json")
    if state != retain(root, scope):
        raise ValueError("Different practice checkpoint")
    bank = Bank.read(state)
    prior = FeedbackPrior.build(bank.entries) if scope == "local" else None
    inputs = runner.inputs()
    definition = digest(inputs)
    source, setup = evaluate.source(root, bank, False)
    if runner.read(source) != setup or runner.read(root / "inputs.json") != inputs:
        raise ValueError("Changed setup")
    expected = [t for t in tasks.design().values() if t["scope"] == scope]
    items = []
    for t in expected:
        items.append(collect(root, t, definition, bank, prior))
        if len(items) % 50 == 0:
            print(scope, len(items), flush=True)
    verify(items, expected, definition)
    packet = dict(schema=SCHEMA, inputs=inputs, setup=setup, items=items)
    main = dest / "learning"
    store(main / f"{scope}.json.gz", packet)
    store(main / f"bank-{scope}.json.gz", state)
    return packet
