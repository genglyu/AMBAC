"""Transfer only compact posture offsets. All controls are reconstructed from new observations."""

from dataclasses import dataclass, replace

import numpy as np

from ..adaptive.neighbour import SinglePassBook
from ..adaptive.ranker import VEHICLES, nominal_time
from ..gate import digest
from ..packet import frozen

# Restrict reuse to a spherical cap, then repair for the actual measured problem.
CAP = np.cos(np.deg2rad(34.0))


def view(row, book):
    """Recover the tied coordinates of an executed periodic path. No absolute pose or torque."""
    record = row["adviser"]
    body = row["request"]["state"]["vehicle"]
    condition = row["estimate"]
    if not (
        record
        and record.get("periodic")
        and row["selected"].startswith("shape.")
        and record.get("practice") == book.practice
        and len(condition["missing"]) == 1
        and record.get("book") == book.identity
    ):
        return None
    side = condition["missing"][0]
    code = body, side, record["direction"]
    _, _, _, joints, k, c, layout = next(entry for entry in book.strokes if entry[:3] == code)
    expanded = np.asarray(record["offsets_rad"], float)
    if expanded.shape != (len(layout), len(joints)):
        raise ValueError("Wrong joint order or length")
    compressed = np.linalg.lstsq(layout, expanded, rcond=None)[0]
    if (
        compressed.shape != k.shape
        or not np.allclose(layout @ compressed, expanded, rtol=0, atol=1e-10)
        or not np.array_equal(c, record["clock_coefficients"])
    ):
        raise ValueError("Incompatible repeat pattern")
    original = row["turn_deg"]
    seconds = row["weftlark"]["assessment"]["metrics"]["cutoff_s"]
    return dict(
        name=body,
        side=side,
        axis=original,
        direction=code[2],
        coefficients=compressed.tolist(),
        schema=digest([joints, c.tolist(), layout.tolist()]),
        loss=condition["loss_fraction"],
        payload=condition["payload_kg"],
        elapsed=seconds,
    )


def key(row):
    return row["name"], row["side"], row["direction"]


def similar(rows, vehicle, axis):
    """One observed winner per calibrated shape; ties are deterministic."""
    selected = {}
    for i, item in enumerate(rows):
        if item["name"] != vehicle:
            continue
        u = np.asarray(item["axis"])
        cos = float(axis @ u / np.linalg.norm(u))
        if cos < CAP:
            continue
        k = key(item)
        if k not in selected or cos > selected[k][0]:
            selected[k] = (cos, i, item)
    return selected


@dataclass(frozen=True)
class Recall:
    # Query-local map. It has no motor or approval interface.
    identity: str
    matches: dict
    rule: str

    def order(self, strokes, estimate, turn, candidates):
        model = estimate.record
        name = estimate.body.craft.name
        if name not in VEHICLES or len(model["missing"]) != 1 or not 21 <= np.linalg.norm(turn) <= 39:
            return list(candidates), dict(skipped="outside_coverage")
        side = model["missing"][0]
        scores = []
        matches = []
        for rank, i in enumerate(candidates):
            k = name, side, i
            known = self.matches.get(k)
            score = -rank * 0.02
            if self.rule == "clock":
                available = next((r for r in strokes if r[:3] == k), None)
                score -= nominal_time(tuple(available[5])) / 24 if available else 6
            elif known:
                cos, record, item = known
                gap = abs(float(model["loss_fraction"]) - item["loss"])
                payload = abs(float(model["payload_kg"]) - item["payload"]) / 2800
                # Verified, nearby, short paths get priority. Always keep the
                # original neighbour set, including entries with no local support.
                score += (
                    1.0
                    + 2 * (cos - CAP)
                    - 0.22 * gap
                    - 0.08 * payload
                    - 0.65 * min(item["elapsed"] / 45, 1)
                )
                matches.append(dict(direction=i, example=record))
            scores.append(round(float(score), 8))
        order = np.argsort(-np.asarray(scores), kind="stable")
        return [candidates[i] for i in order], dict(
            rule=self.rule,
            scores=scores,
            directions=list(candidates),
            matches=matches,
            source=self.identity,
        )


def prepare(base, rows, vehicle, turn, rule):
    """Choose neighbours from the task alone. The measured side gates use at inference."""
    if type(base) is not SinglePassBook or rule not in ("clock", "recall", "transfer"):
        raise ValueError("Unknown proposal family")
    angle = np.linalg.norm(turn)
    if not np.isfinite(angle) or not 21 <= angle <= 39:
        return base
    matches = {} if rule == "clock" else similar(rows, vehicle, np.asarray(turn) / angle)
    out = []
    for slot in base.strokes:
        name, side, i, joints, k, c, layout = slot
        patch = matches.get((name, side, i))
        if patch and rule == "transfer":
            row = patch[2]
            new = np.asarray(row["coefficients"], float)
            if (
                digest([joints, c.tolist(), layout.tolist()]) != row["schema"]
                or new.shape != k.shape
                or not np.isfinite(new).all()
                or np.max(abs(new)) > 2 * np.pi
            ):
                raise ValueError("Invalid learned shape")
            slot = (name, side, i, joints, frozen(new, new.shape), c, layout)
        out.append(slot)
    identity = digest(dict(source=base.practice, rule=rule, selected=list(matches.values())))
    return replace(base, strokes=tuple(out), ranker=Recall(identity, matches, rule))
