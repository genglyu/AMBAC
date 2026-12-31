"""Load an immutable, paired-simulation experience bank for an adaptive request."""

import gzip
import json
from functools import lru_cache
from pathlib import Path

from .. import ROOT
from .adaptive.execution import parse
from .adaptive.neighbour import SinglePassBook
from .adaptive.ranker import VEHICLES
from .learning.bank import Bank

DATA = ROOT / "results/learning"


@lru_cache(maxsize=1)
def repertoire():
    return SinglePassBook.read(
        DATA / "shapes.json", strokes=DATA / "strokes.json", anticipate=True, interleave=True
    )


def load_bank(source):
    if source in ("local", "large"):
        path = DATA / f"bank-{source}.json.gz"
        if not path.is_file():
            raise ValueError("Model calibration changed. No verified bank for the installed fleet.")
    else:
        path = Path(source)
    if path.suffix == ".gz":
        with gzip.open(path, "rt") as file:
            data = json.load(file)
    else:
        data = json.loads(path.read_text())
    bank = Bank.read(data)
    if source in ("local", "large") and bank.scope != source:
        raise ValueError("Unexpected bank for this experiment")
    return bank


def proposer(bank, job, *, screen=False):
    """No scene, latent mass, damage field, simulator, or execution receipt here."""
    vehicle, initial, goal, force = parse(job)
    turn = job["goal"].get("relative_rotvec_deg")
    if turn is None:
        turn = (initial.inv() * goal).as_rotvec(degrees=True).tolist()
        job = job | {"goal": {"relative_rotvec_deg": turn}}
    if bank.scope == "large":
        if vehicle not in VEHICLES or force is not None:
            raise ValueError("Large-turn memory needs a calibrated free-flight vehicle")
        if screen:
            from .screened import prepare

            return prepare(repertoire(), bank, job)
        return bank.guide(job, book=repertoire())
    if screen:
        raise ValueError("Screening requires a retained single-arm bank")
    return bank.guide(job)
