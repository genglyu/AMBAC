"""Rebuild the observation and actuator payload of each 40 ms flight interval.

The original run already replayed every authorization through Rust. Here the
complementary audit joins measured motion to observation, proposal and receipt.
It does not re-integrate a trajectory, call a solver or issue another grant.
"""

import argparse
import gzip
import json
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.control.coupled.command import Program, Reference
from ambac.twin.control.economy.plant import HORIZON, assemble
from ambac.twin.control.economy.shoot import validate
from ambac.twin.control.gate import digest, file_digest, runtime, series_digest
from ambac.twin.control.packet import Motion, capability, proposal
from ambac.twin.control.revision import models, steering, tracking
from ambac.twin.control.revision.delegation import Revision
from ambac.twin.flight import PERIOD
from scripts.conference.direct_records import case
from scripts.conference.media import pack, read
from scripts.conference.revision import experiment as ex

FIELDS = (
    "step_s",
    "time_s",
    "drift_s",
    "torque_frac",
    "peak_power_kW",
    "work_kJ",
    "speed_frac",
    "scalar_Ns",
    "range_excess",
    "wheel_torque_use",
)


def need(condition, reason):
    if not condition:
        raise ValueError(reason)


def packet(z, i):
    angles = z["qpos"][i, 3:]
    rates = z["qvel"][i, 3:]
    return (
        angles,
        rates,
        dict(
            attitude_wxyz=angles[:4].tolist(),
            omega_rad_s=rates[:3].tolist(),
            joint_rad=angles[4:].tolist(),
            joint_rad_s=rates[3:].tolist(),
        ),
    )


def history(stream, belief, data, meta, result, z):
    mode = data["mode"]
    hz = result["hz"]
    prg = Program.read(data["program"])
    validate(belief, prg, mode == "fixed")
    clock = Reference(prg, belief.check, belief.request.target)
    step = 0.01 / (hz // 100)
    stride = round(PERIOD / step)
    ref = clock.sample(np.arange(2 * len(z["t"]) - 1) * (0.5 * step), HORIZON)
    rig = belief.rig
    monitor = Revision(belief, prg, mode=mode, survey=meta["sensors"])
    prior = np.asarray(data["forecast"])
    need(np.max(abs(steering.preview(belief, prg) - prior)) < 1e-10, "Rehearsal mismatch")
    guide = steering.Terminal(belief, prior) if mode in ("fixed", "guided") else None
    need(
        np.array_equal(np.repeat(clock.series, stride, axis=0), z["u"][: hz * 18]),
        "Different jet forces",
    )
    j = events = 0
    pending = None
    for row in stream:
        r = json.loads(row)
        event = r["packet"]["event"]
        op = event["op"]
        events += 1
        if op not in ("observe", "propose", "commit", "ack"):
            continue
        need(op == ("observe", "propose", "commit", "ack")[j % 4], "Unexpected handoff order")
        tick = j // 4
        start = tick * stride
        ns = 40_000_000 * (tick + (op == "ack"))
        need(tick < 450 and int(event["at_ns"]) == ns, "Stale tick")
        if op == "observe":
            angles, rates, sample = packet(z, start)
            values = monitor.inputs.read(angles[:4], rates[:3], angles[4:], rates[3:])
            need(
                r["data"] == sample
                and event["values"] == values
                and event["sample"] == tick + 1
                and int(event["sampled_ns"]) == ns
                and event["clear"],
                "Incorrect observation",
            )
            if guide:
                guide.update(tick, angles, rates)
        elif op == "propose":
            cmd = Motion.tracking(rig, clock.series[tick], ref, start, stride)
            if guide:
                cmd = guide.apply(tick, cmd)
            raw = cmd.export()
            pending = proposal(cmd, rig, z["qvel"][start, 6:], PERIOD, tick + 1, raw, False, ())
            need(
                r["data"] == raw
                and event["values"] == pending
                and event["seq"] == event["sample"] == tick + 1,
                "Proposal differs from observed-data law",
            )
        elif op == "commit":
            write = r["reply"]["result"]["write"]
            need(
                write["values"] == pending
                and write["seq"] == event["seq"] == tick + 1
                and int(write["ends_ns"]) == ns + 40_000_000,
                "Unmatched write",
            )
        else:
            need(event["seq"] == tick + 1, "Different acknowledgement")
        j += 1
    need(
        (j, events) == (1800, 2257) and (guide.history if guide else []) == result["review"],
        "Missing commands or different wheel correction",
    )


def rescore(actual, locked, result, z):
    """Repeat the history checks using saved measurements and native inter-stage peaks.

    Envelope and plume checks use separate original mesh records. The compressed
    servo history retains RK4 quadrature and peaks, not all four intermediate states.
    """
    f = result["state"]["assessment"]
    row = {k: f["metrics"][k] for k in FIELDS}
    need(
        np.allclose(z["qpos"][0], actual.check.x.pos, rtol=0, atol=1e-12) and not z["qvel"][0].any(),
        "Start changed",
    )
    need(
        row["step_s"] == 0.01 / (result["hz"] // 100)
        and row["time_s"] == 18.0
        and row["drift_s"] == 2.0,
        "Different clock",
    )
    need(
        z["integrals"][-1, 9] == row["scalar_Ns"]
        and z["integrals"][-1, 7] / 1000 == row["work_kJ"]
        and np.min(np.diff(z["integrals"][:, 7])) >= 0,
        "Different work or impulse",
    )
    rig = actual.rig
    power = np.maximum(z["qvel"][:, 6:] * z["tau"], 0).sum(axis=1)
    need(
        np.max(np.abs(z["tau"]) / rig.effort) <= row["torque_frac"] + 1e-8
        and power.max() / 1000 <= row["peak_power_kW"] + 1e-8
        and np.max(np.abs(z["tau"][:, -3:]) / rig.effort[-3:]) <= row["wheel_torque_use"] + 1e-8,
        "A peak under-reports saved readings",
    )
    match = tracking.score(actual, row, z, locked=locked, geometry=False).report()
    for key in ("failed", "missing"):

        def numeric(a):
            return [k for k in a if k not in ("history.envelope", "history.plume")]

        need(numeric(match[key]) == numeric(f[key]), "Numerical acceptance changed")
    need(match["metrics"] == f["metrics"], "Different measurements")


def samples(base, z, hz):
    ii = np.arange(0, 20 * hz + 1, hz // 25)
    orient = Rotation.from_quat(z["qpos"][ii, 3:7], scalar_first=True)
    return dict(
        time_s=(np.arange(len(ii)) / 25).tolist(),
        target_error_deg=np.rad2deg((base.request.target.inv() * orient).magnitude()).tolist(),
        omega_deg_s=np.rad2deg(np.linalg.norm(z["qvel"][ii, 3:6], axis=1)).tolist(),
        impulse_Ns=z["integrals"][ii, 9].tolist(),
        positive_kJ=(z["integrals"][ii, 7] / 1000).tolist(),
    )


def audit(path, base, raw, meta, result, receiver):
    data = meta["proposal"]
    hz = result["hz"]
    folder = path / str(hz)
    log = folder / "weftlark.jsonl.gz"
    need(
        read(folder / "outcome.json") == result and result["journal"] == file_digest(log),
        "Journal or separate scoring changed",
    )
    fixed = data["mode"] == "fixed"
    expected = 0 if data["mode"] == "memory" else raw["estimate"]["choice"]["kg"]
    belief = models.changed(base, expected)
    actual = models.changed(base, raw["truth"]["kg"])
    with gzip.open(log, "rb") as stream:
        head = json.loads(next(stream))
        m = head["manifest"]
        need(
            head["summary"] == result["state"]
            and m["receiver_sha256"] == receiver
            and m["run"] == head["summary"]["run"]
            and m["tick_ns"] == 40_000_000
            and m["experiment"]
            == dict(mode=data["mode"], program=data["program"], survey=meta["sensors"])
            and m["capability"] == capability(belief.rig, base.request.export()["state"]["vehicle"])
            and m["request"]["goal"] == base.request.export()["goal"],
            "Receiver, load or scope mismatch",
        )
        proof = dict(sha256=result["journal"], events=head["summary"]["events"], writes=0, checked=False)
        if result["interruption"]:
            need(
                "flight.npz" not in head["artifacts"] and head["summary"]["cause"] != "finished",
                "Unexplained interruption",
            )
            return proof
        src = folder / "flight.npz"
        need(head["artifacts"] == {"flight.npz": file_digest(src)}, "Raw archive not sealed")
        with np.load(src, allow_pickle=False) as series:
            z = dict(series)
        seal = series_digest(z)
        need(seal == result["state"]["series_sha256"], "Unbound motion")
        rescore(actual, fixed, result, z)
        history(stream, belief, data, meta, result, z)
        if meta["axis"] == 8 and hz == 2400:
            proof["trace"] = samples(base, z, hz)
        return proof | dict(checked=True, writes=450, series_sha256=seal)


def bind(path, meta, source):
    return dict(
        summary=file_digest(path / "summary.json"),
        binding=digest(meta),
        audit=file_digest(Path(__file__)),
        inputs=digest(source),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--part", type=int, nargs=2, default=(0, 1))
    p.add_argument("--available", action="store_true", help="Skip incomplete runs without scoring them")
    a = p.parse_args()
    start, stride = a.part
    need(0 <= start < stride, "Invalid worker")
    receiver = file_digest(Path(runtime()))
    src = ex.sources() | dict(receiver=receiver)
    for j, (k, i) in enumerate(ex.design()):
        if j % stride != start:
            continue
        base = None
        at = time.monotonic()
        processed = []
        for mode in ex.MODES:
            path = a.root / "flight" / f"{k}-{i:02}" / mode
            folder = a.root / "audit" / path.parent.name
            proof = folder / (mode + ".json")
            if a.available and not (path / "summary.json").is_file():
                continue
            meta = read(path / "summary.json")
            basis = bind(path, meta, src)
            if proof.exists():
                old = read(proof)
                need(basis.items() <= old.items(), "Different cached audit")
                continue
            raw = ex.survey(a.root, k, i)
            need(
                meta["source"] == basis["inputs"]
                and meta["inputs"] == digest(raw)
                and meta["sensors"] == digest(raw["sensors"])
                and meta["programs"] == digest(ex.retrieval(k, i))
                and (meta["key"], meta["axis"], meta["mode"]) == (k, i, mode),
                "Mixed versions",
            )
            if base is None:
                base = assemble(case(k, i))
            evidence = [audit(path, base, raw, meta, r, receiver) for r in meta["runs"]]
            folder.mkdir(exist_ok=True, parents=True)
            tmp = proof.with_suffix(".part")
            pack(tmp, basis | dict(evidence=evidence))
            tmp.replace(proof)
            processed.append(mode)
        if processed:
            print(j, k, i, round(time.monotonic() - at, 2), *processed, flush=True)


if __name__ == "__main__":
    main()
