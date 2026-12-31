"""Small NumPy-only proposal models. No access to a receiver or the real plant."""

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ...fleet import catalogue_digest
from ..gate import digest, series_digest
from ..packet import frozen
from ..records import sources
from .features import NAMES, approximate, describe
from .identify import InsufficientEvidence
from .path import PathBook
from .policy import proposal, repertoire

VERSION = "ambac.adviser.1"
WIDTHS = {"linear": (6,), "rank": (32, 32, 6), "generate": (32, 32, 3)}
CONTROLS = ("fixed", "local")


def interface():
    return digest(
        dict(
            version=VERSION,
            installation=catalogue_digest(),
            features=NAMES,
            widths=WIDTHS,
            model=sources("adaptive/policy.py", "adaptive/features.py"),
        )
    )


def decode(mode, contact, y):
    """No output can set a motor value, omit settling, or change the grant."""
    if mode in ("rank", "linear"):
        return list(repertoire(contact))[int(np.argmax(y))]
    if mode != "generate":
        raise ValueError("Unknown control proposal")
    duration, share, margin = 1 / (1 + np.exp(-np.clip(y, -40, 40)))
    low, high = (16, 24) if contact else (24, 36)
    ticks = int(np.rint(low + duration * (high - low)))
    percent = int(np.rint(100 * share))
    if percent <= 5 or percent >= 95:
        percent = 0 if percent <= 5 else 100
    if margin >= 0.5:
        return proposal(contact, ticks, 0, margin=True)
    return proposal(contact, ticks, percent)


@dataclass(frozen=True)
class Adviser:
    mode: str
    identity: str
    training: str | None
    mean: np.ndarray | None
    scale: np.ndarray | None
    layers: tuple

    @classmethod
    def read(cls, source):
        if isinstance(source, str) and source in CONTROLS:
            return cls(source, digest([source, interface()]), None, None, None, ())
        with np.load(Path(source), allow_pickle=False) as data:
            mode = str(data["mode"])
            if mode not in WIDTHS or str(data["interface"]) != interface():
                raise ValueError("Adviser was trained for a different model interface")
            training = str(data["training"])
            if len(training) != 64 or any(c not in "0123456789abcdef" for c in training):
                raise ValueError("Missing training fingerprint")
            width = len(NAMES)
            mean = frozen(data["mean"], (width,))
            scale = frozen(data["scale"], (width,))
            if np.min(scale) <= 0:
                raise ValueError("Invalid adviser normalization")
            keys = {"mode", "interface", "training", "mean", "scale"}
            layers = []
            for i, size in enumerate(WIDTHS[mode]):
                w, b = f"w{i}", f"b{i}"
                keys.update((w, b))
                layers.append((frozen(data[w], (width, size)), frozen(data[b], (size,))))
                width = size
            if sorted(data.files) != sorted([*keys, "fingerprint"]):
                raise ValueError("Unexpected adviser fields")
            identity = series_digest({key: data[key] for key in keys})
            if str(data["fingerprint"]) != identity:
                raise ValueError("Adviser fingerprint mismatch")
        return cls(mode, identity, training, mean, scale, tuple(layers))

    def record(self):
        return dict(mode=self.mode, weights=self.identity, training=self.training, version=VERSION)

    def evaluate(self, x):
        z = np.clip((x - self.mean) / self.scale, -8, 8)
        for i, (w, b) in enumerate(self.layers):
            z = z @ w + b
            if i + 1 < len(self.layers):
                z = np.tanh(z)
        if not np.isfinite(z).all():
            raise InsufficientEvidence("Unusable strategy output")
        return z

    def propose(self, body, state, goal, force):
        contact = body.fixture.contact
        if self.mode == "fixed":
            return list(repertoire(contact))[1], self.record()
        x = describe(body, state, goal, force)
        y = -approximate(x) if self.mode == "local" else self.evaluate(x)
        candidate = decode("linear" if self.mode == "local" else self.mode, contact, y)
        return candidate, self.record() | dict(input=digest(x.tolist()), output=y.tolist())


def nominate(adviser, estimate, state, target, force, turn):
    """Only the first, in-domain decision may use a learned proposal."""
    if adviser is None:
        return None, None
    if isinstance(adviser, PathBook):
        return adviser.suggest(estimate, state, target, force, turn)
    b = estimate.body
    if (
        b.craft.name != "rx78"
        or estimate.record["missing"] not in ([], ["left_arm"])
        or not 0.75 <= np.linalg.norm(turn) <= 7.5
        or (force is not None and not 1000 <= force <= 2500)
    ):
        return None, adviser.record() | dict(skipped="outside_practice")
    try:
        proposed, info = adviser.propose(b, state, target, force)
    except (InsufficientEvidence, ArithmeticError, np.linalg.LinAlgError):
        return None, adviser.record() | dict(skipped="unresolved_features")
    return proposed, info | dict(candidate=proposed.name)
