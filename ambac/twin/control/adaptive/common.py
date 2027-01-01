"""Weftlark self-model review for a finite set of sensor-derived stress cases.

No simulator scene, truth labels, or execution permission enter this module.
The Rust self-model reader chooses a column. The abstraction reader is used
only for retrospective inspection of the resulting table.
"""

import hashlib
import json
import math
import subprocess
from dataclasses import replace

import mujoco as mj
import numpy as np

from ..gate import ControlError, digest, encode, file_digest, runtime
from .body import MAX_MASS, PERIOD, STEP, Body
from .identify import InsufficientEvidence
from .policy import repertoire

VERSION = "ambac.common.2"
STRESS = 0.02
GRADES = {"success": "pass", "failure": "fail", "unknown": "unknown"}


def reader(name):
    path = runtime().parent / "examples" / name
    if not path.is_file():
        raise ControlError(f"Build the Weftlark Rust example {name} next to the replay binary")
    return path


def consult(name, data):
    try:
        result = subprocess.run(
            [str(reader(name))], input=encode(data) + b"\n", capture_output=True, timeout=10, check=True
        )
        answer = json.loads(result.stdout)
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        raise ControlError(f"Weftlark {name} unavailable") from exc
    if not isinstance(answer, dict):
        raise ControlError(f"Weftlark {name} rejected the table")
    return answer


def binding():
    return dict(version=VERSION, reader_sha256=file_digest(reader("self_model")), stress=STRESS)


def conditions(payload, damage, record):
    """One-at-a-time perturbations. Never claim a confidence interval or exhaustiveness."""
    yield "identified", payload, damage
    if payload:
        review = record.get("review", {})
        sigma = (review.get("optical_sigma_kg") or 0) if review.get("updated") else 0
        optical = payload * record.get("mass_optical_relative_sigma", 0)
        if not all(math.isfinite(e) and e >= 0 for e in (sigma, optical)):
            raise InsufficientEvidence("Unbounded optical error")
        radius = max(payload * STRESS, optical, sigma)
        for suffix, delta in (("low", -radius), ("high", radius)):
            mass = min(MAX_MASS, max(1.0, payload + delta))
            if mass != payload:
                yield "payload." + suffix, mass, damage
    if damage:
        link, loss = damage
        for suffix, scale in (("low", 1 - STRESS), ("high", 1 + STRESS)):
            fraction = min(0.8, loss * scale)
            if fraction != loss:
                yield "loss." + suffix, payload, (link, fraction)


def revision(record, base, rows):
    """Try a shorter optical filter only for an isolated final drift failure.

    A slow filter extrapolates old velocity innovations through motor cutoff.
    Do not increase the feedback bandwidth for an uncalibrated or noisy camera.
    """
    if record.get("marker_angle_sigma_rad") != 0 or record["interaction"] not in ("free", "rigid"):
        return None
    if any(all(r["outcome"] == "success" for r in rows[i :: len(base)]) for i in range(len(base))):
        return None
    eligible = []
    for i, choice in enumerate(base):
        column = rows[i :: len(base)]
        if column[0]["outcome"] == "success" and all(
            r["outcome"] == "success"
            or (r["outcome"] == "failure" and r.get("failed") == ["constraints.joint_drift_deg"])
            for r in column
        ):
            eligible.append((column[0]["cost"], i, choice))
    return replace(min(eligible)[2], tracking_window=10) if eligible else None


def evaluate_grid(estimate, state, goal, force, strategies):
    from .rehearse import forecast

    model = estimate.body
    method = binding() | dict(
        choices=list(strategies),
        conditions=[],
        engine="MuJoCo",
        engine_version=mj.__version__,
        step_s=STEP,
        feedback_s=PERIOD,
        prediction="One passive interval, fixed estimated model, simulated noiseless marker feedback",
        score="minimax(duration_s+positive_work_J/20000+torque_frac+0.1*joint_travel_rad)",
    )
    plants = []
    for key, mass, damage in conditions(model.payload, model.damage, estimate.record):
        plant = model if key == "identified" else Body(model.craft, model.fixture, mass, damage=damage)
        method["conditions"].append(
            dict(
                name=key,
                payload_kg=mass,
                part=damage[0] if damage else None,
                loss_fraction=damage[1] if damage else 0.0,
                model_xml_sha256=hashlib.sha256(plant.xml.encode()).hexdigest(),
            )
        )
        plants.append((key, plant))

    def simulate(key, plant, choice):
        try:
            result = forecast(plant, state, goal, choice, force, observed=model)
        except (InsufficientEvidence, ArithmeticError, np.linalg.LinAlgError) as exc:
            result = dict(outcome="unknown", reason=str(exc))
        return dict(candidate=choice.name, condition=key, **result)

    base = list(strategies.values())
    rows = [simulate(key, plant, choice) for key, plant in plants for choice in base]
    if revised := revision(estimate.record, base, rows):
        method["before_revision"] = rank(method, rows)
        strategies[revised.name] = revised
        method["choices"].append(revised.name)
        # Keep every original counterexample. Evaluate the new closed-loop
        # program on the entire grid, including the identified model.
        for i, (key, plant) in enumerate(plants, 1):
            rows.insert(i * (len(base) + 1) - 1, simulate(key, plant, revised))
    return method, rows


def rank(method, rows):
    """Minimize the worst passing cost. Only Rust may suggest a common column."""
    names = method["choices"]
    labels = [c["name"] for c in method["conditions"]]
    if (
        not labels
        or not names
        or len(set(names)) != len(names)
        or len(set(labels)) != len(labels)
        or [(r["condition"], r["candidate"]) for r in rows] != [(k, n) for k in labels for n in names]
    ):
        raise ValueError("Incomplete common forecast grid")
    grades = [GRADES[row["outcome"]] for row in rows]
    costs = []
    for i in range(len(names)):
        scores = [r["cost"] for r in rows[i :: len(names)] if r["outcome"] == "success"]
        if any(not math.isfinite(s) or s < 0 for s in scores):
            raise ValueError("Invalid common forecast score")
        costs.append(max(scores, default=None))
    order = sorted(range(len(names)), key=lambda i: math.inf if costs[i] is None else costs[i])
    matrix = [[grades[k * len(names) + i] for i in order] for k in range(len(labels))]
    query = dict(complete=False, rows=matrix, views=[], observed=None)
    answer = consult("self_model", query)
    passing = [j for j in range(len(names)) if all(row[j] == "pass" for row in matrix)]
    action = passing[0] if passing else None
    expected = dict(
        decision="common" if passing else "unknown",
        action=action,
        remaining=len(labels),
        view=None,
        worst=None,
    )
    if answer != expected:
        raise ControlError("Invalid common-column review")
    ordered = [names[i] for i in order]
    selected = None if action is None else ordered[answer["action"]]
    return dict(
        selected=selected,
        grades=grades,
        ordered=ordered,
        query=query,
        answer=answer,
        worst_passing_cost=costs,
    )


def check(plan, installed):
    """Check the complete grid again before advice and during independent event replay."""
    method = plan["method"]
    snapshot = plan["snapshot"]
    record = snapshot["estimate"]
    damage = (record["part"], record["loss_fraction"]) if record.get("part") else None
    samples = [
        (k, m, d[0] if d else None, d[1] if d else 0.0)
        for k, m, d in conditions(record["payload_kg"], damage, record)
    ]
    contact = record["interaction"] in ("push", "cable")
    base = list(repertoire(contact))
    names = [c.name for c in base]
    original = [r for r in plan["predictions"] if r["candidate"] in names]
    before = None
    if len(original) != len(samples) * len(names):
        raise ValueError("Incomplete self-model catalogue")
    if revised := revision(record, base, original):
        before = rank(method | dict(choices=names), original)
        names.append(revised.name)
    if (
        installed != binding()
        or any(method.get(k) != v for k, v in installed.items())
        or method["choices"] != names
        or method.get("before_revision") != before
        or samples
        != [(c["name"], c["payload_kg"], c["part"], c["loss_fraction"]) for c in method["conditions"]]
        or method["conditions"][0]["model_xml_sha256"] != snapshot["model_xml_sha256"]
        or len(plan["packets"]) != 1
    ):
        raise ValueError("Mismatched self-model scope")
    expected = rank(method, plan["predictions"])
    if plan.get("self_model") != expected or expected["selected"] != plan["selected"]:
        raise ValueError("Inconsistent self-model decision")
    packet = plan["packets"][0]
    query, reply = packet["query"], packet["reply"]
    rows = plan["predictions"]
    if (
        query["method"] != digest(method)
        or query["snapshot"] != digest(snapshot)
        or query["jobs"] != [{k: r[k] for k in ("branch", "candidate", "condition")} for r in rows]
        or reply["query"] != digest(query)
        or reply["choice"] != expected["selected"]
        or reply["predictions"]
        != [
            dict(branch=r["branch"], grade=g, trace=digest(r))
            for r, g in zip(rows, expected["grades"], strict=True)
        ]
    ):
        raise ValueError("Unbound self-model predictions")


def inspect_grid(plan, query):
    """Retrospective only. All hypotheses share one history at selection time."""
    decision = plan["self_model"]
    basis = dict(
        task=digest(plan["snapshot"]),
        phase="proposal",
        domain="ambac",
        model=digest(plan["method"]),
        epoch=str(plan["packets"][0]["query"]["request"]),
        plans=decision["ordered"],
    )
    current = dict(basis, task=query["snapshot"], model=query["method"], epoch=str(query["request"]))
    return consult(
        "abstraction",
        dict(
            abstraction="1",
            basis=basis,
            current=current,
            scope="pass",
            rows=[["same", "history", grades] for grades in decision["query"]["rows"]],
        ),
    )
