"""A bounded second lookup after an inadmissible single-arm proposal.

Axis labels are retrieval keys, never replacement objectives. These internal
model trials grant no command permission. The selected shape still goes through
the ordinary forecast and the live measurement/command gate.
"""

from pathlib import Path

import numpy as np

from ..gate import digest, file_digest
from .path import DIRECTIONS, PathBook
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
        initial = base(estimate, state, target, force, turn)
        if "direction" not in initial[1] or not self.deform or not self.anticipate:
            return initial
        more = neighbours(self.strokes, estimate, turn)
        if not more:
            return initial

        trials = []
        first = initial[1]["direction"]
        for i in [first, *more]:
            path, record = initial if i == first else base(estimate, state, target, force, DIRECTIONS[i])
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
                    return path, record | dict(lookups=trials)
        return initial[0], initial[1] | dict(lookups=trials)


class SinglePassBook(SearchBook):
    """Request sharing of identical rollouts inside this one decision only."""

    def record(self):
        return super().record() | dict(review="ambac.local_rollouts.1")
