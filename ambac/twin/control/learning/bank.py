"""Versioned practice state. Only the proposer changes between fresh simulations."""

import json
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np

from ...fleet import catalogue_digest
from ..adaptive.body import calibrated
from ..adaptive.execution import public_profile
from ..adaptive.features import approximate
from ..gate import digest, encode, file_digest
from .long import prepare, view
from .short import FeedbackPrior, contact, propose, residual

SCHEMA = "ambac.retained/1"


@lru_cache(maxsize=16)
def profile(name):
    return digest(public_profile(calibrated(name)))


@lru_cache(maxsize=1)
def revision():
    sources = {p.name: file_digest(p) for p in sorted(Path(__file__).parent.glob("*.py"))}
    return digest(dict(catalogue_sha256=catalogue_digest(), code=sources))


def check_pair(grades):
    a, b = grades
    if (
        [r["step_us"] for r in grades] != [5000, 2500]
        or a["trial"] != b["trial"]
        or a["scope"] != b["scope"]
        or a["run"] == b["run"]
        or a["inputs"] != b["inputs"]
        or a["index"] != b["index"]
        or not a["run"]
        or not b["run"]
        or a["evidence"] == b["evidence"]
        or any(
            r["receipt"] != "unknown" or r["mode"] != "practice" or r["suite"] != "drill" for r in grades
        )
    ):
        raise ValueError("Incompatible training evidence")
    if any(r["outcome"] != "success" for r in grades):
        return False
    if any(not r["rebuilt"] or r["writes"] <= 0 or not r["evidence"] or r["failed"] for r in grades):
        raise ValueError("Unverified execution")
    return True


@dataclass(frozen=True)
class Bank:
    scope: str
    entries: tuple = ()
    history: tuple = ()

    def __post_init__(self):
        if self.scope not in ("local", "large") or len(self.entries) > 512 or len(self.history) > 1024:
            raise ValueError("Unregistered scope or capacity")

    def export(self):
        raw = dict(
            schema=SCHEMA,
            revision=revision(),
            scope=self.scope,
            entries=self.entries,
            history=self.history,
        )
        return json.loads(encode(raw | dict(identity=digest(raw))))

    @classmethod
    def read(cls, record):
        raw = json.loads(encode(record))
        identity = raw.pop("identity")
        if identity != digest(raw) or raw["schema"] != SCHEMA or raw["revision"] != revision():
            raise ValueError("Practice source or model changed")
        obj = cls(raw["scope"], tuple(raw["entries"]), tuple(raw["history"]))
        if len(set(r["trial"] for r in obj.history)) != len(obj.history):
            raise ValueError("Repeated trial")
        if [r["entry"] for r in obj.history if "entry" in r] != [digest(v) for v in obj.entries]:
            raise ValueError("Practice lineage mismatch")
        for entry in obj.entries:
            if entry["calibration"] != profile(entry["name"]):
                raise ValueError("Vehicle or calibration changed")
        return obj

    def advance(self, grades, report=None, *, features=None, book=None):
        """Before admission, log the prediction made with only the past prefix."""
        good = check_pair(grades)
        b = grades[1]
        if self.scope != b["scope"] or any(r["trial"] == b["trial"] for r in self.history):
            raise ValueError("Wrong family or repeated training case")
        proof = dict(
            trial=b["trial"],
            sources=[r["evidence"] for r in grades],
            index=b["index"],
            outcomes=[r["outcome"] for r in grades],
        )
        record = None
        if good:
            if not report or report["reference"] or report["fixed_probes"]:
                raise ValueError("A normal independently assessed result is required")
            name = report["request"]["state"]["vehicle"]
            receipt = report["weftlark"]
            if (
                receipt["run"] != b["run"]
                or receipt["outcome"] != "success"
                or receipt["physical_outcome"] != "unknown"
                or report["calibration"] != profile(name)
                or report["selected"] != b["first"]
                or report["completed_with"] != b["last"]
                or report["replans"]
                and self.scope == "large"
            ):
                raise ValueError("Practice does not belong to this result")
            if self.scope == "large":
                if book is None or features is not None:
                    raise ValueError("Missing shape library")
                record = view(report, book)
            else:
                if name != "rx78" or features is None or book is not None:
                    raise ValueError("Missing response vector")
                x = np.asarray(features, dtype=float)
                prior = FeedbackPrior.build(self.entries)
                guess, _ = propose(x, prior.weights)
                cold = int(np.argmin(approximate(x)))
                scores = b["scores"]
                actions = [r["action"] for r in scores]
                if b["first"] not in actions:
                    raise ValueError("Unregistered response")
                proof.update(cold=cold, proposed=guess, chosen=actions.index(b["first"]))
                if contact(x) != (b["interaction"] in ("cable", "push")):
                    raise ValueError("Changed contact observation")
                if contact(x):
                    delta = residual(x, scores)
                    if delta is not None:
                        record = dict(name=name, key=x.tolist(), delta=delta.tolist())
            if record is not None:
                record.update(calibration=profile(name), survey=b["survey_sha"])
                proof["entry"] = digest(record)
        return Bank(self.scope, self.entries + ((record,) if record else ()), self.history + (proof,))

    def guide(self, job, *, book=None, rule="transfer"):
        """Use only the public goal and calibration. Fresh observations follow in adapt()."""
        name = job["state"]["vehicle"]
        rows = [r for r in self.entries if r["name"] == name]
        if any(r["calibration"] != profile(name) for r in rows):
            raise ValueError("Changed calibration")
        if self.scope == "local":
            if name != "rx78" or book is not None:
                raise ValueError("Invalid short-action calibration")
            return FeedbackPrior.build(rows)
        if not book:
            raise ValueError("Missing base repertoire")
        return prepare(book, rows, name, job["goal"]["relative_rotvec_deg"], rule)
