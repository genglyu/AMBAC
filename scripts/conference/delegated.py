"""Exercise the exact 130 selected schedules via fresh Weftlark simulation grants."""

import argparse
import gzip
import json
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import numpy as np

from ambac.twin.control import scheduled
from ambac.twin.control.gate import ControlError, digest, file_digest, replay, series_digest
from ambac.twin.control.packet import words
from ambac.twin.control.platform import Execution, Supervision
from ambac.twin.control.spline_clock import Curve
from ambac.twin.control.tracking import Candidate, Oriented, evaluate
from ambac.twin.design_data import ORDER
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_trim import FLIGHT
from ambac.twin.pace import Timed
from scripts.conference import direct_records as dr
from scripts.conference import pathcheck, selection, valve_test
from scripts.conference.atlas_data import HZ
from scripts.conference.media import OUT, ROOT, pack, read

PATH = OUT / "data/delegated.json"
DT = 1_000_000_000 // HZ
# Inject at the final barrier before this write (or omit its input frame).
STOPS = {
    "veto": (1, "vetoed"),
    "revoke": (13, "revoked"),
    "reconnect": (29, "reconnected"),
    "missing": (57, "revoked"),
}


def design():
    for i in range(26):
        for key in ORDER:
            yield key, i, None
    for stop in STOPS:
        yield "ball", 8, stop


def name(slot):
    key, i, stop = slot
    return f"{key}-{i:02}" + ("-" + stop if stop else "")


@lru_cache(maxsize=1)
def inputs():
    base = ROOT / "ambac/twin/control"
    sources = [Path(__file__), selection.PATH, base.parent / "flight.py"]
    sources.extend(
        base / (k + ".py")
        for k in ("scheduled", "evidence", "session", "platform", "gate", "packet", "coupled/command")
    )
    return dict(
        schema="ambac.selected.delegation/1",
        hashes={str(path.resolve().relative_to(ROOT)): file_digest(path) for path in sources},
        hz=HZ,
        refinement_hz=2400,
        coast_s=2,
        world="simulation",
    )


@lru_cache(maxsize=1)
def menu():
    data = read(selection.PATH)
    selection.table(data)
    return {
        (key, i): item["choices"]["allow"]
        for key, tasks in data["vehicles"].items()
        for i, item in enumerate(tasks)
    }


@lru_cache(maxsize=1)
def direct():
    trials, counters = selection.records()
    rows = {}
    for r in trials:
        if not r["passed"] or r["study"] not in selection.NORMAL:
            continue
        rows[dr.identifier(dr.code(r))] = r
        if not valve_test.eligible(r):
            continue
        counter = counters[dr.code(r)]
        for key in ("repair", "off_verified"):
            if key in counter:
                other = valve_test.counterpart(r, counter, repair=key == "repair")
                rows[dr.identifier(dr.code(other))] = other
    return rows


def spline_job(label):
    key, i, ticks, params, _ = pathcheck.tasks()[label]
    req, rig, ch, inv = initial(key + FLIGHT[key][0])
    req = replace(req, target=scheduled.target(i), bounds=dict(min_margin=0.01), search="spline")
    clock = Timed(Curve(inv, req.target, params["offsets_rad"]), np.array(params["clock_coefficients"]))
    if abs(clock.seconds() * HZ - ticks) > 1e-7:
        raise ValueError("Different spline duration")
    path = Oriented(clock, ch.x.R, ch.x.com)
    return req, ch, Candidate("ambac-spline", rig, path, ticks / HZ, 0, True, 12, {})


def spline(label, policy):
    key, i, ticks, params, _ = pathcheck.tasks()[label]
    choice = next(selection.baseline(key, i, read(OUT / "data/atlas.json"), []))
    if menu()[key, i] != choice:
        raise ValueError("Different spline source")
    pathcheck.verify(label)
    metrics, checked = evaluate(*spline_job(label), fine=True)
    expected = series_digest(checked)
    req, ch, candidate = spline_job(label)
    e = Execution(
        req,
        candidate.rig,
        candidate.name,
        ticks / HZ,
        supervision=policy,
        proposal=params,
        axis=i,
        forecast=metrics,
        reference_sha256=expected,
    )
    with e.run():
        m, z = evaluate(req, ch, candidate, fine=True, execution=e)
        return scheduled.identical(e, z, m, expected)


def policy_for(stop, receiver):
    if stop is None:
        return Supervision(receiver=receiver)
    seq, _ = STOPS[stop]
    if stop == "missing":
        return Supervision(receiver=receiver, sample_available=lambda i: i != seq - 1)
    return Supervision(receiver=receiver, barrier=lambda n: stop if n == seq else None)


def launch(slot, receiver):
    key, i, stop = slot
    policy = policy_for(stop, receiver)
    w = menu()[key, i]
    if w["source"].startswith("spline/"):
        return spline(f"{key}-{i:02}", policy)
    r = direct()[w["source"]]
    if selection.direct(r) != w or dr.code(r)[1:3] != (key, i):
        raise ValueError("Unmatched program")
    return scheduled.execute(key, i, w["mode"], r["commands"], supervision=policy)


def timeline(events, ticks, stop):
    """Enforce ordered tick, observation, proposal, final write and receipt times."""
    n = STOPS[stop][0] - 1 if stop else ticks
    expected = ["configure", "delegate"] + ["tick", "observe", "propose", "commit", "ack"] * n
    if stop:
        expected += ["tick"] + (["ask", "revoke"] if stop == "missing" else ["observe", "propose", stop])
    else:
        expected += ["tick", "finish", "effect", "verify", "exit"]
    ops = [r["packet"]["event"] for r in events]
    if [op["op"] for op in ops] != expected:
        raise ValueError("Unexplained interruption or extra write")
    for seq in range(1, n + 1):
        j = 2 + (seq - 1) * 5
        tick, observe, proposal, commit, ack = ops[j : j + 5]
        if (
            any(int(e["at_ns"]) != (seq - 1) * DT for e in (tick, observe, proposal, commit))
            or int(ack["at_ns"]) != seq * DT
            or any(e["seq"] != seq for e in (proposal, commit, ack))
            or observe["sample"] != seq
            or proposal["sample"] != seq
            or words(events[j + 2]["data"]) != proposal["values"][4:8]
            or events[j + 3]["reply"]["result"]["write"]
            != dict(seq=seq, ends_ns=str(seq * DT), values=proposal["values"])
        ):
            raise ValueError("Unpaired observation or write")
    for e in ops[2 + n * 5 :]:
        delay = 2_000_000_000 if e["op"] in ("verify", "effect", "exit") else 0
        if int(e["at_ns"]) != n * DT + delay:
            raise ValueError("Wrong exit, interruption or coast clock")


def execute(slot, folder, peers):
    try:
        result = launch(slot, peers[0])
    except ControlError as error:
        if slot[2] is None or not getattr(error, "execution", None):
            raise
        journal = error.execution
        journal.save(folder)
    else:
        if slot[2]:
            raise ValueError("Ignored stop")
        folder.mkdir(exist_ok=True, parents=True)
        np.savez_compressed(folder / "flight.npz", **result.series)
        result.journal.save(folder, artifacts=["flight.npz"])
    return audit(slot, folder, peers)


def audit(slot, folder, peers):
    key, i, stop = slot
    winner = menu()[key, i]
    with gzip.open(folder / "weftlark.jsonl.gz", "rb") as f:
        header = json.loads(next(f))
        timeline([json.loads(line) for line in f], winner["ticks"], stop)
    manifest = header["manifest"]
    m = header["summary"]
    exp = manifest["experiment"]
    if (
        manifest["receiver_sha256"] != file_digest(peers[0])
        or manifest["world"] != "simulation"
        or manifest["run"] != m["run"]
        or manifest["clock"] != "mujoco.ns"
        or manifest["tick_ns"] != DT
        or manifest["command_ticks"] != winner["ticks"]
        or exp["axis"] != i
        or manifest["request"]["options"]["mode"] != scheduled.MODES[winner["mode"]]
        or manifest["request"]["goal"]["attitude_wxyz"]
        != scheduled.target(i).as_quat(scalar_first=True).tolist()
    ):
        raise ValueError("Mismatched grant")
    if winner["source"].startswith("spline/"):
        expected = pathcheck.tasks()[name(slot)][3]
    else:
        raw = direct()[winner["source"]]
        expected = raw["commands"]
        if any(
            not np.isclose(v, original[k], atol=1e-8, rtol=1e-7)
            for row, original in zip(exp["forecast"], raw["readings"], strict=True)
            for k, v in row.items()
        ):
            raise ValueError("Forecast no longer reproduces selected case")
    if expected != exp["proposal"]:
        raise ValueError("Different input motion")
    for peer in peers:
        if replay(folder, peer) != m:
            raise ValueError("Mismatch at receiver")
    row = dict(
        label=name(slot),
        choice=winner,
        method=digest(inputs()),
        receivers=[file_digest(p) for p in peers],
        run=m["run"],
        journal=header["sha256"],
        forecast=exp["reference_sha256"],
        measured=m.get("series_sha256"),
        model=manifest["model_sha256"],
        program=digest(expected),
        outcome=m["outcome"],
        physical_outcome=m["physical_outcome"],
        cause=m["cause"],
        writes=m["writes"],
        acks=m["acknowledgements"],
        samples=m["samples"],
        events=m["events"],
        uncertain=m["uncertain"],
        requests=m["help_requests"],
        assessment=m["assessment"],
    )
    return check(slot, row)


def check(slot, r):
    key, i, stop = slot
    w = menu()[key, i]
    n = STOPS[stop][0] - 1 if stop else w["ticks"]
    missing = stop == "missing"
    if (
        r["label"] != name(slot)
        or r["method"] != digest(inputs())
        or r["choice"] != w
        or len(r["receivers"]) != 3
        or len(set(r["receivers"])) != 3
        or len(r["run"]) != 32
        or any(len(r[field]) != 64 for field in ("model", "forecast", "program", "journal"))
        or r["physical_outcome"] != "unknown"
        or r["uncertain"] is not False
        or r["writes"] != n
        or r["acks"] != n
        or r["samples"] != n + int(stop is not None and not missing)
        or r["events"] != n * 5 + (5 if missing else 6 if stop else 7)
        or r["requests"] != int(missing)
    ):
        raise ValueError("Invalid selected execution")
    a = r["assessment"]
    if stop:
        if (
            r["cause"] != STOPS[stop][1]
            or r["outcome"] != "unknown"
            or a is not None
            or r["measured"] is not None
        ):
            raise ValueError("Improper success after interruption")
        return r
    if (
        r["cause"] != "finished"
        or r["outcome"] != "success"
        or r["measured"] != r["forecast"]
        or not a
        or a["grades"] != dict(target="pass", constraints="pass", history="pass")
        or a["failed"]
        or a["missing"]
        or a["outcome"] != "success"
        or a["metrics"]["coast_samples"] != 4801
        or a["metrics"]["unpowered"] is not True
    ):
        raise ValueError("Unverified exit")
    from ambac.twin.control.evidence import Findings

    f = Findings()
    f.check(a["metrics"])
    if f.grades() != a["grades"]:
        raise ValueError("Invalid coast measurements")
    return r


def validate(archive):
    rows = archive["results"]
    if (
        archive["inputs"] != inputs()
        or archive["checksum"] != digest(rows)
        or len({r["run"] for r in rows}) != len(rows)
        or len({r["journal"] for r in rows}) != len(rows)
        or len({tuple(r["receivers"]) for r in rows}) != 1
    ):
        raise ValueError("Duplicate execution or changed cohort")
    return [check(s, r) for s, r in zip(design(), rows, strict=True)]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--peers", type=Path, nargs=3, metavar=("RUST", "CPP", "PYTHON"))
    p.add_argument("--action", choices=["run", "audit", "collect", "check"], default="run")
    p.add_argument("--shard", type=int, nargs=2, default=(0, 1))
    p.add_argument("--only", nargs="+")
    a = p.parse_args()
    rank, count = a.shard
    full = a.action in ("collect", "check")
    if not 0 <= rank < count or (full and (count != 1 or a.only)):
        p.error("Invalid subset")
    if a.only and set(a.only) - {name(s) for s in design()}:
        p.error("Unexpected task")
    if not full and (not a.peers or len({file_digest(x) for x in a.peers}) != 3):
        p.error("Supply three distinct receivers")
    if full and selection.collect() != read(selection.PATH):
        raise ValueError("Different selection")
    if a.action == "check":
        rows = validate(read(PATH))
    else:
        rows = []
        for slot in list(design())[rank::count]:
            if a.only and name(slot) not in a.only:
                continue
            folder = a.folder / name(slot)
            path = folder / "outcome.json"
            if a.action == "audit":
                if audit(slot, folder, a.peers) != read(path):
                    raise ValueError("Changed journal")
            if a.action == "run" and not path.is_file():
                row = execute(slot, folder, a.peers)
                part = path.with_suffix(".partial")
                pack(part, row)
                part.replace(path)
            row = check(slot, read(path))
            rows.append(row)
            print(name(slot), row["cause"], row["writes"], flush=True)
        if a.action == "collect":
            report = dict(inputs=inputs(), results=rows, checksum=digest(rows))
            validate(report)
            pack(PATH, report)
    if full:
        print(
            len(rows),
            sum(r["outcome"] == "success" for r in rows),
            sum(r["writes"] for r in rows),
            sum(r["events"] for r in rows),
        )


if __name__ == "__main__":
    main()
