"""Compare a retained seed and the public seed on the currently identified body.

The lookup angle, catalogue and full forecast allowance are the same in every
mode. A clock prediction can order a trial but never authorize a command.
"""

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .adaptive.neighbour import SinglePassBook, neighbours
from .adaptive.path import DIRECTIONS, PathBook
from .adaptive.rehearse import attempt
from .gate import digest, file_digest

MODES = ("catalogue", "substitute", "screen")


def residual(record):
    return min(r["error_deg"] + 180 * max(r["gap_deficit_m"] - 0.0005, 0) for r in record["corrections"])


def shortlist(choices, state, first):
    """One path with two clocks, or a faster new proposal backed by the old one."""
    usable = {
        name: pair
        for name, pair in choices.items()
        if pair[0] is not None and (first or residual(pair[1]) <= 0.1)
    }
    if not usable:
        return []
    if len(usable) == 2:
        raw, old = usable["catalogue"]
        learned, new = usable["practice"]
        if residual(new) <= 0.1 and (residual(old) > 0.1 or learned.count < raw.count):
            return [("practice", learned, learned, new), ("catalogue", raw, raw, old)]
        name = "catalogue"
    else:
        name = next(iter(usable))
    path, record = usable[name]
    return [
        (name, path, candidate, record)
        for candidate in (path, path.slower(state))
        if candidate is not None
    ]


@dataclass(frozen=True)
class Screened(PathBook):
    """Adapt a goal-specific book. Never mutates either catalogue or coefficients."""

    variant: str = "screen"
    proposed: SinglePassBook | None = None
    goal_deg: tuple = ()
    vehicle: str = ""

    def record(self):
        return super().record() | dict(
            screening="ambac.screened.1",
            variant=self.variant,
            target_deg=list(self.goal_deg),
            vehicle=self.vehicle,
            review_limit=2,
            source=self.proposed.ranker.identity if self.proposed else None,
            implementation=file_digest(Path(__file__)),
        )

    def suggest(self, estimate, state, target, force, turn):
        if estimate.body.craft.name != self.vehicle or not np.allclose(
            turn, self.goal_deg, rtol=0, atol=1e-7
        ):
            raise ValueError("Practice search is bound to a different goal")
        if force is not None or estimate.body.fixture.contact or len(estimate.record["missing"]) != 1:
            return super().suggest(estimate, state, target, force, turn)
        vehicle = estimate.body.craft.name
        side = estimate.record["missing"][0]
        first = int(np.argmax(DIRECTIONS @ turn))
        indices = [first, *neighbours(self.strokes, estimate, turn)]
        matches = self.proposed.ranker.matches if self.proposed else {}
        log = []
        fallback = None
        for direction in indices:
            key = vehicle, side, direction
            code = turn if direction == first else DIRECTIONS[direction]
            evidence = dict(direction=direction, shapes={}, reviews=[])
            log.append(evidence)
            solutions = {}
            if key not in matches or self.variant != "substitute":
                solutions["catalogue"] = super().suggest(estimate, state, target, force, code)
            if key in matches and self.variant != "catalogue":
                evidence["example"] = matches[key][1]
                solutions["practice"] = PathBook.suggest(
                    self.proposed, estimate, state, target, force, code
                )
            for name, (path, entry) in solutions.items():
                ref = dict(proposal=digest(entry), before=entry.get("before"))
                if path is None:
                    ref.update(skipped=entry["skipped"])
                else:
                    ref.update(ticks=path.count, residual=residual(entry), timing=entry["timing"])
                evidence["shapes"][name] = ref
            trials = shortlist(solutions, state, first == direction)
            if direction == first:
                fallback = (trials[0][1], trials[0][3]) if trials else next(iter(solutions.values()))
            for name, path, candidate, entry in trials:
                outcome = attempt(estimate.body, state, target, candidate, force)
                evidence["reviews"].append(
                    dict(
                        origin=name,
                        candidate=candidate.name,
                        outcome=outcome["outcome"],
                        forecast=digest(outcome),
                        reason=outcome.get("reason", outcome.get("failed")),
                    )
                )
                if outcome["outcome"] == "success":
                    # The main planner independently checks this proposal and
                    # the reserve clock again before using either of them.
                    return path, entry | self.record() | dict(lookups=log, origin=name)
        if fallback is None:
            raise ValueError("No direction for the requested primary lookup")
        path, entry = fallback
        return path, entry | self.record() | dict(lookups=log, origin=None)


def prepare(book, bank, job, *, variant="screen"):
    if variant not in MODES or bank.scope != "large" or type(book) is not SinglePassBook:
        raise ValueError("Unrecognized single-arm comparison")
    turn = tuple(job["goal"]["relative_rotvec_deg"])
    if len(turn) != 3 or not 21 <= np.linalg.norm(turn) <= 39 or book.ranker:
        raise ValueError("Only 21–39 degree requests with the original lookup order are supported")
    proposed = bank.guide(job, book=book, rule="transfer") if variant != "catalogue" else None
    return Screened(
        **{key: getattr(book, key) for key in PathBook.__dataclass_fields__},
        goal_deg=turn,
        vehicle=job["state"]["vehicle"],
        proposed=proposed,
        variant=variant,
    )
