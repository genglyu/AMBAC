"""A bounded, explicit simulation memory. An old solution never authorizes a write."""

import numpy as np

from ..gate import digest
from .excitation import NPROBE

VERSION = "ambac.experience.1"
MAX_ENTRIES = 96


def signature(pulses):
    return np.array([p.after - p.before for p in pulses[: NPROBE - 1]]).ravel()


def relative(left, right):
    return float(np.linalg.norm(left - right) / max(1e-8, np.linalg.norm(right)))


def distance_to(pulses):
    """Compare like motor inputs across practice and execution.

    A dense contact survey may change the excitation from pulse three.
    Only the first two responses then share the same motor inputs. Keep
    all five in the record for identification and independent checks.
    """
    signal = signature(pulses)
    if pulses[0].samples:
        signal = signal[: 2 * len(pulses[0].before)]

    def response(entry):
        return relative(np.asarray(entry["response"])[: len(signal)], signal)

    return response


def practice(memory, result):
    """Record only completed, independently graded simulation executions."""
    report = result.report
    if report.get("adviser") or report.get("common"):
        raise ValueError("Do not mix supervised model trials into catalogue practice")
    if report["weftlark"]["outcome"] != "success" or report["reference"] or report["fixed_probes"]:
        raise ValueError("Only successful adaptive executions supply positive examples")
    profile = report["calibration"]
    entries = read(memory, profile)
    run = report["weftlark"]["run"]
    if any(r["run"] == run for r in entries):
        raise ValueError("Repeated experience")
    model = report["estimate"]
    payload = model["payload_kg"]
    for review in report["load_reviews"]:
        if review["updated"]:
            payload = review["payload_kg"]
    actual = report["weftlark"]["assessment"]["metrics"]
    record = dict(
        run=run,
        series=report["weftlark"]["series_sha256"],
        response=report["response"],
        interaction=model["interaction"],
        missing=model["missing"],
        part=model["part"],
        payload_kg=payload,
        loss_kg=model["loss_kg"],
        turn_deg=report["turn_deg"],
        strategy=report["completed_with"],
        work_J=actual["positive_work_J"],
        comparison=report["comparison"],
    )
    body = dict(version=VERSION, calibration=profile, entries=(entries + [record])[-MAX_ENTRIES:])
    return body | dict(sha256=digest(body))


def read(memory, profile):
    if memory is None:
        return []
    if not isinstance(memory, dict) or set(memory) != {"version", "calibration", "entries", "sha256"}:
        raise ValueError("Invalid experience structure")
    data = {k: v for k, v in memory.items() if k != "sha256"}
    entries = memory["entries"]
    if (
        memory["sha256"] != digest(data)
        or memory["version"] != VERSION
        or memory["calibration"] != profile
        or not isinstance(entries, list)
        or not 1 <= len(entries) <= MAX_ENTRIES
        or len({entry["run"] for entry in entries}) != len(entries)
    ):
        raise ValueError("Incompatible experience or calibration")
    return entries


def prior(entries, pulses):
    if not entries:
        return None
    return min(entries, key=distance_to(pulses))


def recommend(entries, estimate, turn, pulses):
    """Require at least two nearby reviewed actions, ordered by measured similarity."""
    compare = distance_to(pulses)
    model = estimate.record
    nearby = []
    for record in entries:
        if (
            record["interaction"] != model["interaction"]
            or record["missing"] != model["missing"]
            or record["part"] != model["part"]
        ):
            continue
        response = compare(record)
        direction = relative(np.asarray(record["turn_deg"]), turn)
        mass = abs(record["payload_kg"] - model["payload_kg"]) / max(1000.0, model["payload_kg"])
        if response > 0.25 or direction > 1.25 or mass > 0.85:
            continue
        distance = response + direction * 0.25 + mass * 0.1
        nearby.append((distance, record))
    if len(nearby) < 2:
        return None
    votes = {}
    for distance, row in sorted(nearby, key=lambda pair: pair[0])[:5]:
        strategy = row["strategy"]
        votes[strategy] = votes.get(strategy, 0) + 1 / (0.05 + distance)
    return max(votes, key=votes.get)
