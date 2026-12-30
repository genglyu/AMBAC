"""Paired supplement. Keep every first pass and never relax physical checks."""

import argparse
import json
import time
from pathlib import Path

from ambac.twin.control.economy.dynamics import check_identity
from ambac.twin.control.economy.search import candidate
from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from scripts.conference.economy import header, warm_start

INITIAL = "7456c95868eed2b67d184308fcdf6cec68060dac"
FIRST = "cb2f0829324349f26c0edb1cb4d9037397609c073675effa41b2ae2a49671cb1"


def plans(a, prior):
    # Add a constrained restart of *every* locked comparison at the rated
    # capacity, including plans already accepted by the independent dynamics.
    if prior["study"] == "rated" or not prior["locked"]["readings"]:
        yield "locked", dict(enforce=True, initial=1.0, attempts=1)
    if not prior["active"]["readings"]:
        # The bipeds can move only while all their moving nozzles are off.
        # Restrict their workspace to reduce contact. Exact effort constraints
        # on the other designs also account for the reaction of the rotor base.
        if a.window:
            yield "active", dict(enforce=False, initial=0.43, attempts=9)
        else:
            yield "active", dict(enforce=True, initial=1.0, attempts=7)


def context(first, key, i, study):
    a, ctx = header(key, i, study)
    previous = json.loads(first.read_text())
    before = ctx | dict(sources=FIRST)
    if (
        not before.items() <= previous.items()
        or "locked" not in previous
        or "active" not in previous
        or study not in ("fixed", "rated")
    ):
        raise ValueError("Missing or incompatible original run")
    context = ctx | dict(
        script=file_digest(Path(__file__)), previous=file_digest(first), original=INITIAL
    )
    return a, previous, context


def run(folder, key, i, study):
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{study}-{key}-{i:02}.json"
    first = folder.parent / "fuel1" / path.name
    a, old, record = context(first, key, i, study)
    check_identity(a)
    if path.exists():
        seen = json.loads(path.read_text())
        if any(seen[k] != v for k, v in record.items()):
            raise ValueError("Cannot reuse a different supplement")
        record = seen
    for name, options in plans(a, old):
        if name in record:
            continue
        start = time.monotonic()
        print(key, i, study, name, options, flush=True)
        warm = old["locked"]["commands"]
        if not warm and name == "active":
            warm = record["locked"]["commands"]
        trial, _ = candidate(
            a, name == "locked", log=lambda r: print(r, flush=True), warm=warm_start(a, warm), **options
        )
        record[name] = dict(**trial, options=options, wall_s=time.monotonic() - start)
        temp = path.with_suffix(".part")
        temp.write_text(json.dumps(record, allow_nan=False, sort_keys=True, separators=(",", ":")))
        temp.replace(path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("key", choices=ORDER)
    parser.add_argument("i", type=int, choices=range(26))
    parser.add_argument("study", choices=("fixed", "rated"))
    run(**vars(parser.parse_args()))
