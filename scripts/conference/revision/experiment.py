"""Run the full controller on fresh sensor-only estimates in matched five-body flights.

All evaluations begin with an empty grant. Sensor packets are generated once and
are shared across methods. The true change goes only to the simulator and scorer.
"""

import argparse
import os
import time
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np

from ambac.twin.control import revision
from ambac.twin.control.economy.plant import assemble
from ambac.twin.control.gate import ControlError, digest, file_digest, replay, runtime
from ambac.twin.control.revision import planner, tracking
from ambac.twin.control.revision.delegation import Revision
from ambac.twin.control.revision.models import changed
from ambac.twin.design_data import ORDER
from scripts.conference import economy, fuel
from scripts.conference.direct_records import case
from scripts.conference.media import ROOT, pack, read

HERE = Path(__file__).parent
STEPS = (12, 24)
SOURCE = Path(revision.__file__).parent
MODES = planner.ARMS


def design():
    # Interleave the five machines; support a complete small set of development jobs.
    return [(k, i) for i in [8] + [j for j in range(26) if j != 8] for k in ORDER]


def survey(folder, key, axis):
    raw = read(folder / "sensors" / f"{key}-{axis}.json")
    if raw["name"] != key or raw["axis"] != axis:
        raise ValueError("Mismatched probe")
    return raw


def sources():
    files = [
        *SOURCE.glob("*.py"),
        Path(__file__),
        HERE / "probes.mjs",
        fuel.SUMMARY,
        Path(fuel.__file__),
    ]
    files.extend(
        SOURCE.parent / k for k in ("session.py", "gate.py", "sensing.py", "evidence.py", "packet.py")
    )
    return dict(
        economy=economy.sources(),
        study={str(f.relative_to(ROOT)): file_digest(f) for f in sorted(files)},
        mujoco=mj.__version__,
        numpy=np.__version__,
    )


@lru_cache(maxsize=1)
def bank():
    return fuel.documents()


def retrieval(key, axis):
    slot = key, axis, "rated"
    runs = bank()[fuel.label(*slot)]
    fuel.checked(slot, runs)
    return {role: d["commands"] for role, d in fuel.selected(slot, runs)}


def program(base, observation, mode, pair):
    """Use only the fit. Report a refused action without inventing a duration."""
    t0 = time.monotonic()
    fit = observation["choice"]
    p = None
    try:
        p = planner.plan(base, fit, mode, pair["locked" if mode == "fixed" else "active"])
    except (ArithmeticError, np.linalg.LinAlgError) as e:
        result = dict(deferred=str(e))
    else:
        result = p.export()
    return p, result | dict(planning_wall_s=time.monotonic() - t0)


def execute(base, truth, plan, packet, res, dest):
    """Control is bound to the estimate; the scoring model is the perturbed plant."""
    if dest.exists():
        raise ValueError("Refuse to overwrite another execution")
    stage = dest.with_name(dest.name + f".stage-{os.getpid()}")
    stage.mkdir(parents=True)
    real = changed(base, truth["kg"])
    locked = plan.mode == "fixed"
    feedback = plan.feedback()
    run = Revision(plan.estimate, plan.program, mode=plan.mode, survey=packet)
    at = time.monotonic()
    try:
        with run.run():
            stats, z = tracking.fly(
                real, plan.estimate, plan.program, locked, res, session=run, feedback=feedback
            )
            f = tracking.score(real, stats, z, locked=locked)
            run.verify(f, z)
    except (ArithmeticError, ControlError) as e:
        # Retain physical interruptions, never absorb a transport or solver error.
        expected = {
            "Body contact",
            "Unexpected contact on the grid",
            "Smooth path needs contact feedback",
            "Observation outside body limits",
            "Invalid joint trajectory",
        }
        if str(e) not in expected or not getattr(e, "execution", None):
            raise
        artifacts = []
        interruption = str(e)
    else:
        np.savez_compressed(stage / "flight.npz", **z)
        artifacts = ["flight.npz"]
        interruption = None
    run.journal.save(stage, artifacts=artifacts)
    state = replay(stage)
    if (
        state != run.journal.summary
        or state["uncertain"]
        or not interruption
        and (
            state["phase"] != "closed"
            or state["writes"] != 450
            or state["acknowledgements"] != 450
            or state["events"] != 2257
        )
    ):
        raise ValueError("Incomplete or unreproducible execution")
    result = dict(
        hz=res * 100,
        interruption=interruption,
        review=feedback.history if feedback else [],
        journal=file_digest(stage / "weftlark.jsonl.gz"),
        state=state,
        elapsed_wall_s=time.monotonic() - at,
    )
    pack(stage / "outcome.json", result)
    stage.rename(dest)
    return result


def trial(folder, key, i, mode, expected):
    row = survey(folder, key, i)
    pair = retrieval(key, i)
    base = assemble(case(key, i))
    path = folder / "flight" / f"{key}-{i:02}" / mode
    path.mkdir(parents=True, exist_ok=True)
    packet = digest(row["sensors"])
    provenance = dict(
        key=key,
        axis=i,
        mode=mode,
        inputs=digest(row),
        programs=digest(pair),
        sensors=packet,
        source=digest(expected),
    )
    archive = path / "summary.json"
    if archive.exists():
        last = read(archive)
        if not provenance.items() <= last.items():
            raise ValueError("Changed cached run")
        return last
    plan, proposal = program(base, row["estimate"], mode, pair)
    fixed = path / "proposal.json"
    log = provenance | dict(proposal=proposal)
    if fixed.exists():
        last = read(fixed)
        proposal["planning_wall_s"] = last["proposal"]["planning_wall_s"]
        if digest(last) != digest(log):
            raise ValueError("Different controller on resume")
    else:
        pack(fixed, log)
    runs = []
    if plan:
        for res in STEPS:
            fil = path / str(100 * res)
            if fil.exists():
                result = read(fil / "outcome.json")
                if result["state"] != replay(fil):
                    raise ValueError("Bad prior execution")
            else:
                result = execute(base, row["truth"], plan, packet, res, fil)
            runs.append(result)
    output = log | dict(runs=runs)
    pack(archive, output)
    return output


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--part", type=int, nargs=2, default=(0, 1))
    p.add_argument("--limit", type=int, default=130)
    p.add_argument("--modes", nargs="+", choices=MODES, default=MODES)
    args = p.parse_args()
    start, stride = args.part
    if not (0 <= start < stride and 0 < args.limit <= 130):
        raise ValueError("Invalid slice")
    src = sources() | dict(receiver=file_digest(Path(runtime())))
    for j, (k, i) in enumerate(design()[: args.limit]):
        if j % stride != start:
            continue
        for mode in args.modes:
            t = time.monotonic()
            doc = trial(args.root, k, i, mode, src)
            statuses = [
                r["state"]["outcome"] if not r["interruption"] else "interrupted" for r in doc["runs"]
            ]
            print(
                j,
                k,
                i,
                mode,
                round(time.monotonic() - t, 1),
                *(statuses or ["deferred", doc["proposal"]["deferred"]]),
                flush=True,
            )
    if src != sources() | dict(receiver=file_digest(Path(runtime()))):
        raise ValueError("Source changed during execution")


if __name__ == "__main__":
    main()
