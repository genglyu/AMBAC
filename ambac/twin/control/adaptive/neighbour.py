"""A bounded second lookup after an inadmissible single-arm proposal.

Axis labels are retrieval keys, never replacement objectives. These internal
model trials grant no command permission. The selected shape still goes through
the ordinary forecast and the live measurement/command gate.
"""

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..gate import digest, file_digest
from .path import DIRECTIONS, PathBook
from .ranker import Ranker
from .rehearse import attempt

ADDITIONAL = 4


def neighbours(strokes, estimate, turn):
    """Use only calibrated entries for the observed topology and joint order."""
    valid = {
        index
        for name, part, index, joints, *_ in strokes
        if estimate.record["missing"] == [part]
        and estimate.body.craft.name == name
        and tuple(estimate.body.names) == joints
    }
    scores = DIRECTIONS @ np.asarray(turn)
    first = int(np.argmax(scores))
    return [int(i) for i in np.argsort(-scores, kind="stable") if i != first and i in valid][:ADDITIONAL]


class SearchBook(PathBook):
    """Keep the first passing path, with at most four additional templates."""

    def record(self):
        return super().record() | dict(
            lookup="ambac.neighbour.1",
            budget=ADDITIONAL,
            implementation=file_digest(Path(__file__)),
        )

    def suggest(self, estimate, state, target, force, turn, *, examine=attempt):
        base = super().suggest
        if (
            not self.deform
            or not self.anticipate
            or np.linalg.norm(turn) < 1e-6
            or force is not None
            or estimate.body.fixture.contact
            or estimate.body.n < 3
        ):
            return base(estimate, state, target, force, turn)
        more = neighbours(self.strokes, estimate, turn)
        if not more:
            return base(estimate, state, target, force, turn)
        first = int(np.argmax(DIRECTIONS @ turn))
        order = [first, *more]
        extra = {}
        if isinstance(self, SinglePassBook) and self.ranker:
            order, ranking = self.ranker.order(self.strokes, estimate, turn, order)
            if sorted(order) != sorted([first, *more]):
                raise ValueError("Ranking must be a permutation of admissible directions")
            extra["ranking"] = ranking
        trials = []
        initial = None
        for i in order:
            path, record = base(estimate, state, target, force, turn if i == first else DIRECTIONS[i])
            if i == first:
                initial = path, record
            row = dict(direction=i, suggestion=digest(record), reviews=[])
            trials.append(row)
            if path is None:
                row.update(skipped=record["skipped"])
                continue
            history = record["corrections"]
            residual = min(h["error_deg"] + 180 * max(h["gap_deficit_m"] - 0.0005, 0) for h in history)
            row.update(residual=residual)
            if i != first and residual > 0.1:
                row.update(skipped="shape_residual")
                continue
            for motion in (path, path.slower(state)):
                if motion is None:
                    continue
                result = examine(estimate.body, state, target, motion, force)
                row["reviews"].append(
                    dict(
                        candidate=motion.name,
                        outcome=result["outcome"],
                        forecast=digest(result),
                        reason=result.get("reason", result.get("failed")),
                    )
                )
                if result["outcome"] == "success":
                    return path, record | extra | dict(lookups=trials)
        if initial is None:
            raise ValueError("Missing primary direction")
        return initial[0], initial[1] | extra | dict(lookups=trials)


@dataclass(frozen=True)
class SinglePassBook(SearchBook):
    """Request sharing of identical rollouts inside this one decision only."""

    ranker: Ranker | None = None

    def record(self):
        row = super().record() | dict(review="ambac.local_rollouts.1")
        if self.ranker is not None:
            row.update(
                ranker=self.ranker.identity,
                ranker_source=file_digest(Path(__file__).with_name("ranker.py")),
            )
        return row
