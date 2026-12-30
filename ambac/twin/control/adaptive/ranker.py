"""Small inference-only orderer. A change of rank cannot bypass any prediction."""

import json
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.special import expit

from ..gate import digest
from ..packet import frozen
from .path import DIRECTIONS, phase_clock

SCHEMA = "ambac.ordering/1"
DEADLINE_SCHEMA = "ambac.ordering.18s/1"
DEADLINE_BONUS = 5.0
VEHICLES = ("ball_ms_crown", "zeong_ms_wire", "oggo_ms_rcs")
WIDTH = 24
INPUTS = 24
TIME_WEIGHT = 0.25
SHAPES = {
    "mean": (INPUTS,),
    "scale": (INPUTS,),
    "W": (INPUTS, WIDTH),
    "b": (WIDTH,),
    "V": (WIDTH, 2),
    "c": (2,),
}


@lru_cache(maxsize=256)
def nominal_time(clock):
    return phase_clock(np.array(clock))[0]


def features(strokes, name, side, loss, payload, axis, candidates):
    """Only public practice and current estimates. No scene, timing or simulation state."""
    u = np.asarray(axis, float)
    if u.shape != (3,) or not np.isfinite(u).all() or np.linalg.norm(u) < 1e-9:
        raise ValueError("Invalid target direction")
    if name not in VEHICLES or side not in ("left_arm", "right_arm"):
        raise ValueError("Unregistered single-arm structure")
    u = u / np.linalg.norm(u)
    common = [*(float(name == v) for v in VEHICLES), float(side == "left_arm"), loss, payload / 2800, *u]
    first = int(np.argmax(DIRECTIONS @ u))
    rows = []
    for i in candidates:
        item = next((r for r in strokes if r[:3] == (name, side, i)), None)
        sizes = [0.0] * 4
        if item is not None:
            _, _, _, _, k, c, layout = item
            sizes = [
                1.0,
                nominal_time(tuple(c)) / 90,
                len(layout) / 300.0,
                float(np.sqrt(np.mean(k * k))),
            ]
        v = DIRECTIONS[i]
        rows.append([*common, *v, *(u - v), *abs(u - v), u @ v, float(i == first), *sizes])
    rows = np.asarray(rows, dtype=float)
    if rows.shape != (len(candidates), INPUTS) or not np.isfinite(rows).all():
        raise ValueError("Invalid selection features")
    return rows


def evaluate(weights, rows):
    x = (rows - weights["mean"]) / weights["scale"]
    h = np.tanh(x @ weights["W"] + weights["b"])
    return expit(h @ weights["V"] + weights["c"])


def priority(y, *, deadline=False):
    if deadline:
        return y[:, 0] * (1 + DEADLINE_BONUS * y[:, 1])
    return y[:, 0] * (1 - TIME_WEIGHT * y[:, 1])


@dataclass(frozen=True)
class Ranker:
    identity: str
    parameters: tuple
    deadline: bool = False

    @classmethod
    def read(cls, path, practice):
        data = json.loads(Path(path).read_text())
        if not isinstance(data, dict) or set(data) != {"schema", "weights", "practice", "training"}:
            raise ValueError("Unrecognized ranker")
        if (
            data["schema"] not in (SCHEMA, DEADLINE_SCHEMA)
            or not practice
            or data["practice"] != practice
        ):
            raise ValueError("Ranker and periodic library disagree")
        if not isinstance(data["training"], str) or len(data["training"]) != 64:
            raise ValueError("Missing training reference")
        raw = data["weights"]
        if not isinstance(raw, dict) or raw.keys() != SHAPES.keys():
            raise ValueError("Invalid network layout")
        arrays = []
        for key, shape in SHAPES.items():
            a = np.asarray(raw[key])
            if (
                a.shape != shape
                or a.dtype.kind not in "iuf"
                or not np.isfinite(a).all()
                or np.max(np.abs(a)) > 1e4
            ):
                raise ValueError("Malformed ranking parameters")
            if key == "scale" and np.min(a) < 1e-4:
                raise ValueError("Ranking scale is too small")
            arrays.append(frozen(a, shape))
        return cls(digest(data), tuple(arrays), data["schema"] == DEADLINE_SCHEMA)

    def order(self, strokes, estimate, turn, candidates):
        name = estimate.body.craft.name
        r = estimate.record
        # The score is calibrated for these public, single-damage 30 degree tasks.
        if (
            name not in VEHICLES
            or len(r["missing"]) != 1
            or abs(np.linalg.norm(turn) - 30) > 1e-5
            or r.get("part") not in (None, "hull")
        ):
            return list(candidates), dict(skipped="outside_training_family")
        features_in = features(
            strokes, name, r["missing"][0], r["loss_fraction"], r["payload_kg"], turn, candidates
        )
        y = evaluate(dict(zip(SHAPES, self.parameters, strict=True)), features_in)
        # Quantize only the ranking key, reducing sensitivity to last-bit differences.
        scores = np.round(priority(y, deadline=self.deadline), 8)
        order = np.argsort(-scores, kind="stable")
        return [candidates[i] for i in order], dict(
            inputs=digest(features_in.tolist()), directions=candidates, scores=scores.tolist()
        )
