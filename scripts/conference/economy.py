"""Run a complete matched-clock case in isolation. Never count unverified suggestions."""

import argparse
import hashlib
import json
import sys
import time
from pathlib import Path

import casadi
import mujoco
import numpy as np
import scipy

from ambac.twin.control import economy
from ambac.twin.control.coupled.correct import factors
from ambac.twin.control.coupled.transcribe import Proposal
from ambac.twin.control.economy.dynamics import check_identity
from ambac.twin.control.economy.plant import GENEROUS, RATED, assemble
from ambac.twin.control.economy.search import candidate
from ambac.twin.control.gate import digest
from ambac.twin.design_data import ORDER
from ambac.twin.flight import PERIOD
from scripts.conference.direct_records import case
from scripts.conference.media import ROOT

STUDIES = dict(rated=RATED, fixed=0.0, generous=GENEROUS)


def sources():
    folder = Path(economy.__file__).parent
    control = folder.parent
    twin = control.parent
    files = [
        *folder.glob("*.py"),
        *(control / "coupled").glob("*.py"),
        *(twin / name for name in ("effort.py", "flight.py", "ms_aperture.py", "ms_comparison.py")),
        Path(__file__),
    ]
    return {str(f.relative_to(ROOT)): hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(files)}


def header(key, i, study):
    a = assemble(case(key, i), STUDIES[study])
    record = dict(
        key=key,
        axis=i,
        study=study,
        hardware=a.settings(),
        geometry=digest(a.request.craft.plant.xml),
        sources=digest(sources()),
        tools=dict(
            mujoco=mujoco.__version__,
            numpy=np.__version__,
            casadi=casadi.__version__,
            scipy=scipy.__version__,
            python=sys.version.split()[0],
        ),
    )
    return a, record


def warm_start(a, command):
    if not command:
        return None
    dt = np.array(command["ticks"]) * PERIOD
    C, V, _ = factors(dt)
    acc = np.array(command["accel_rad_s2"])
    return Proposal(
        a.start[:, None] + acc @ C.T, acc @ V.T, acc, None, np.array(command["valves_N"])[a.ids], dt
    )


def run(folder, key, i, study):
    a, record = header(key, i, study)
    check_identity(a)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{study}-{key}-{i:02}.json"

    def save():
        text = json.dumps(record, allow_nan=False, sort_keys=True, separators=(",", ":"))
        path.with_suffix(".part").write_text(text)
        path.with_suffix(".part").replace(path)

    if path.exists():
        old = json.loads(path.read_text())
        if any(old[k] != v for k, v in record.items()):
            raise ValueError("Refuse to pool incompatible experiments")
        record = old
    for name in ["locked"] if study == "generous" else ["locked", "active"]:
        if name in record:
            continue
        start = time.monotonic()
        print(key, i, study, name, flush=True)
        trial, _ = candidate(
            a,
            name == "locked",
            log=lambda row: print(row, flush=True),
            warm=warm_start(a, record["locked"]["commands"]) if name == "active" else None,
        )
        record[name] = dict(**trial, wall_s=time.monotonic() - start)
        save()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("key", choices=ORDER)
    parser.add_argument("i", type=int, choices=range(26))
    parser.add_argument("study", choices=STUDIES)
    run(**vars(parser.parse_args()))
