"""Run or independently replay bounded locomotion trials on the Weftlark receiver."""

import argparse
import json
import tempfile
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
from functools import lru_cache, partial
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.biped_sensors import Calibration
from ambac.twin.control.gate import ControlError, record_rejection, replay, series_digest
from ambac.twin.control.locomotion import COURSE, Push, perform, prepare, replay_control
from ambac.twin.ms_carrier import CASES

BARE = ("rx78", "zaku")
SUITES = ("baseline", "compose", "running", "air", "refine", "loaded", "stress")
EXTRA = (
    "placement",
    "handoff",
    "inertial",
    "spikes",
    "observation",
    "equipment",
    "vision",
    "holdout",
    "transfer",
    "follow",
    "after",
    "quiet",
    "retained",
    "unseen",
    "fine",
    "gaps",
)
PROGRAMS = (
    "run:4",
    "sprint:6",
    "run:4 jump run:4",
    "run:4 accelerate sprint:6",
    "run:4 jump run:4 jump run:4",
)


@dataclass(frozen=True)
class Trial:
    group: str
    name: str
    sequence: str = str(COURSE)
    step_us: int = 500
    mode: str = "sensed"
    time: float = 0.0
    side: float = 0.0
    sensors: Calibration | None = None
    seed: int = 0
    blackout: tuple | None = None


def noisy(factor):
    return Calibration(
        **{k: v if k.endswith("_ms") else v * factor for k, v in asdict(Calibration()).items()}
    )


def cases(group):
    if group == "baseline":
        for key in (*BARE, *CASES):
            for step in (500, 250):
                yield Trial(group, key, step_us=step)
    elif group == "compose":
        for key in BARE:
            for recipe in PROGRAMS:
                yield Trial(group, key, recipe)
    elif group == "running":
        for key in BARE:
            yield Trial(group, key, mode="joint")
            for t in (1.82, 10.25):
                for speed in (-0.12, 0.12):
                    yield Trial(group, key, time=t, side=speed)
    elif group in ("air", "refine"):
        for key in BARE:
            for t in (4.14, 4.53, 4.92):
                for speed in (-0.13, -0.06, 0.06, 0.13):
                    if group == "refine":
                        yield Trial(group, key, step_us=250, time=t, side=speed)
                    else:
                        for mode in ("timed", "sensed"):
                            yield Trial(group, key, mode=mode, time=t, side=speed)
    elif group == "loaded":
        for key in CASES:
            for speed in (-0.08, 0.08):
                yield Trial(group, key, time=4.23, side=speed)
    elif group == "stress":
        for key in BARE:
            for speed in (-0.3, 0.3):
                yield Trial(group, key, time=4.2, side=speed)
    elif group == "placement":
        # Previously unseen times and impulses. Simulate the ablation and
        # the new response with exactly the same disturbance and step.
        for t in (4.08, 4.41, 4.79):
            for speed in (-0.074, -0.035, 0.035, 0.074):
                for step in (500, 250):
                    for mode in ("shared", "sensed"):
                        yield Trial(group, "zaku-rifle", step_us=step, mode=mode, time=t, side=speed)
    elif group == "handoff":
        for step in (500, 250, 125):
            for speed in (0.0, -0.08, 0.08):
                yield Trial(group, "zaku-rifle", step_us=step, time=4.23, side=speed)
    elif group in ("inertial", "spikes"):
        # Same realization within each mode pair. All exposure times,
        # impulses and seeds are independent of the tuning experiments.
        seed = 20270120
        for key in BARE:
            for t in (4.05, 4.37, 4.86):
                for speed in (-0.113, 0.113):
                    if group == "inertial":
                        for step in (500, 250):
                            yield Trial(
                                group,
                                key,
                                step_us=step,
                                time=t,
                                side=speed,
                                sensors=Calibration(),
                                seed=seed,
                            )
                    else:
                        for mode in ("instant", "sensed"):
                            yield Trial(
                                group, key, mode=mode, time=t, side=speed, sensors=noisy(10), seed=seed
                            )
                    seed += 1

    elif group == "follow":
        for old in ("equipment", "holdout", "transfer"):
            for c in cases(old):
                if c.name == "zaku-launcher" and c.mode == "sensed":
                    yield replace(c, group=group, mode="follow")
    elif group == "quiet":
        seed = 20270501
        for step in (500, 250):
            for scale in (0, 1, 10):
                for mode in ("sensed", "follow"):
                    yield Trial(
                        group, "zaku-launcher", step_us=step, mode=mode, sensors=noisy(scale), seed=seed
                    )
                seed += 1
    elif group == "retained":
        for old in ("after", "quiet"):
            for c in cases(old):
                if c.mode == "follow":
                    yield replace(c, group=group)
    elif group in ("after", "unseen"):
        if group == "after":
            seed = 20270421
            times = (4.10, 4.39, 4.72)
            speeds = (-0.078, -0.041, 0.041, 0.078)
        else:
            seed = 20270512
            times = (4.18, 4.54)
            speeds = (-0.069, -0.051, 0.051, 0.069)
        for t in times:
            for speed in speeds:
                for step in (500, 250):
                    for mode in ("sensed", "follow"):
                        yield Trial(
                            group,
                            "zaku-launcher",
                            step_us=step,
                            mode=mode,
                            time=t,
                            side=speed,
                            sensors=Calibration(),
                            seed=seed,
                        )
                    seed += 1
    elif group == "fine":
        seed = 20270530
        for scale in (0, 1, 10):
            for speed in (-0.067, 0.0, 0.067):
                for mode in ("sensed", "follow"):
                    yield Trial(
                        group,
                        "zaku-launcher",
                        mode=mode,
                        step_us=125,
                        time=4.31,
                        side=speed,
                        sensors=noisy(scale),
                        seed=seed,
                    )
                seed += 1
    elif group == "gaps":
        # Lose optical fixes around unloading, within and beyond the declared TTL.
        for i, speed in enumerate((-0.067, 0.067)):
            for duration in (0.02, 0.08):
                yield Trial(
                    group,
                    "zaku-launcher",
                    mode="follow",
                    time=4.31,
                    side=speed,
                    sensors=Calibration(),
                    seed=20270611 + i,
                    blackout=(6.0, duration),
                )
    elif group == "observation":
        for i, key in enumerate(BARE):
            for j, sequence in enumerate(PROGRAMS):
                yield Trial(group, key, sequence, sensors=Calibration(), seed=20270201 + 10 * i + j)
    elif group == "equipment":
        for i, name in enumerate(CASES):
            for side in (-0.07, 0.07):
                yield Trial(group, name, time=4.19, side=side, sensors=Calibration(), seed=20270221 + i)
    elif group == "vision":
        for i, name in enumerate(BARE):
            for delay, blackout in ((5, (4.12, 0.02)), (5, (4.12, 0.08)), (35, None), (50, None)):
                yield Trial(
                    group,
                    name,
                    time=4.13,
                    side=0.09,
                    sensors=Calibration(delay_ms=delay),
                    seed=20270301 + i,
                    blackout=blackout,
                )
    elif group == "holdout":
        seed = 20270310
        for name in (*BARE, *CASES):
            for t in (4.16, 4.66):
                for sign in (-1, 1):
                    side = sign * (0.122 if name in BARE else 0.065)
                    yield Trial(
                        group,
                        name,
                        time=t,
                        side=side,
                        sensors=noisy(10 if name in BARE else 1),
                        seed=seed,
                    )
                    seed += 1
    elif group == "transfer":
        seed = 20270410
        for t in (4.02, 4.49):
            for side in (-0.073, 0.073):
                for step in (500, 250):
                    for mode in ("shared", "sensed"):
                        yield Trial(
                            group,
                            "zaku-launcher",
                            step_us=step,
                            mode=mode,
                            time=t,
                            side=side,
                            sensors=Calibration(),
                            seed=seed,
                        )
                    seed += 1


@lru_cache(maxsize=3)
def program(name, sequence):
    return prepare(name, sequence)


def run(entry, *, folder, reference):
    # Long 125/250 us journals can exceed the user's shared tmpfs quota.
    # The worker owns its directory choice and anonymous spill files.
    tempfile.tempdir = str(folder.resolve())
    index, trial = entry
    dest = folder / f"{index:03d}-{trial.group}-{trial.name}"
    row = dict(index=index, trial=asdict(trial))
    try:
        result = perform(
            program(trial.name, trial.sequence),
            step_us=trial.step_us,
            mode=trial.mode,
            push=Push(trial.time, trial.side) if trial.side else None,
            sensors=trial.sensors,
            seed=trial.seed,
            blackout=trial.blackout,
        )
    except OSError as error:
        # A journal contains an open file and cannot cross a process queue.
        raise RuntimeError(f"Trial {index} could not write its evidence: {error}") from None
    except (ControlError, ArithmeticError) as error:
        if not hasattr(error, "execution"):
            raise
        journal = error.execution
        path = record_rejection(dest, error, journal.manifest["request"])
        row.update(reason=str(error), path=str(path.relative_to(folder)))
    else:
        journal = result.execution
        result.save(dest)
        r = result.report
        if trial.sensors:
            request = json.loads((dest / "request.json").read_text())
            with np.load(dest / "sensors.npz", allow_pickle=False) as raw:
                derived, actions = replay_control(
                    request, raw, program=program(trial.name, trial.sequence)
                )
            if series_digest(derived) != r["balance"]["states_sha256"] or any(
                not np.array_equal(result.series[k], a) for k, a in derived.items()
            ):
                raise ValueError("Onboard observation reconstruction mismatch")
            if any(not np.array_equal(result.series[k], a) for k, a in actions.items()):
                raise ValueError("Onboard torque reconstruction mismatch")
            if not np.array_equal(result.series["tau"], actions["request"]):
                raise ValueError("Actuation differs from the reconstructed command")
            row["reconstructed"] = len(derived)
            row["commands_reconstructed"] = len(actions["request"])
        row.update(
            path=dest.name,
            reason=journal.summary["assessment"]["failed"],
            stances=len(r["stances"]),
            impulse_error_m_s=r["impulse_error_m_s"],
            peak_torque=r["torque"]["ratio"],
            peak_rate=r["rate"]["ratio"],
            min_margin_deg=r["min_margin_deg"],
            work_MJ=r["positive_work_MJ"],
            balance=r["balance"],
            motion=r.get("segments"),
            hurdles=r.get("hurdles", [r.get("hurdle")]),
        )
        if reference and trial.group == "baseline":
            previous = reference / f"{trial.name}-{trial.step_us}" / "course.npz"
            with np.load(previous, allow_pickle=False) as saved:
                row.update(
                    arrays=len(saved.files),
                    changed=[
                        k
                        for k in saved.files
                        if k not in result.series or not np.array_equal(saved[k], result.series[k])
                    ],
                )
    s = journal.summary
    if s["physical_outcome"] != "unknown" or s["uncertain"] or s["writes"] != s["acknowledgements"]:
        raise ValueError("Unexpected control transport failure")
    row.update(
        **{
            k: s[k]
            for k in ("outcome", "run", "writes", "acknowledgements", "events", "help_requests", "cause")
        }
    )
    if hasattr(journal.events, "close"):
        journal.events.close()
    write(dest / "trial.json", row)
    print(
        index,
        trial.group,
        trial.name,
        trial.mode,
        trial.time,
        trial.side,
        s["outcome"],
        row["reason"],
        flush=True,
    )
    return row


def audit(row, *, peers, folder):
    for receiver in peers:
        summary = replay(folder / row["path"], receiver)
        if any(row[k] != summary[k] for k in ("events", "run", "outcome", "writes", "acknowledgements")):
            raise ValueError("Replay mismatch")
    print("replayed", row["index"], row["events"], flush=True)
    return int(row["events"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--reference", type=Path)
    p.add_argument("--suite", choices=SUITES + EXTRA, action="append")
    p.add_argument("--workers", type=int, default=3)
    p.add_argument("--peer", type=Path, action="append")
    p.add_argument("--replay-only", action="store_true")
    a = p.parse_args()
    if a.replay_only:
        if not a.peer:
            p.error("--replay-only needs a receiver")
        rows = json.loads((a.folder / "runs.json").read_text())
    else:
        a.folder.mkdir(parents=True)
        trials = [c for suite in a.suite or SUITES for c in cases(suite)]
        write(a.folder / "conditions.json", [asdict(c) for c in trials])
        with ProcessPoolExecutor(a.workers) as workers:
            rows = list(
                workers.map(partial(run, folder=a.folder, reference=a.reference), enumerate(trials))
            )
        write(a.folder / "runs.json", rows)
        counts = Counter((r["trial"]["group"], r["trial"]["mode"], r["outcome"]) for r in rows)
        totals = dict(
            counts={"/".join(key): v for key, v in counts.items()},
            events=sum(r["events"] for r in rows),
            writes=sum(r["writes"] for r in rows),
            compared=sum(r.get("arrays", 0) for r in rows),
            reconstructed=sum(r.get("reconstructed", 0) for r in rows),
            commands_reconstructed=sum(r.get("commands_reconstructed", 0) for r in rows),
            changed=sum(len(r.get("changed", [])) for r in rows),
        )
        write(a.folder / "totals.json", totals)
        print(json.dumps(totals, indent=2), flush=True)
    if a.peer:
        with ProcessPoolExecutor(a.workers) as workers:
            events = sum(workers.map(partial(audit, folder=a.folder, peers=a.peer), rows))
        write(
            a.folder / "replayed.json",
            dict(runs=len(rows), events=events, peers=[str(p) for p in a.peer]),
        )


if __name__ == "__main__":
    main()
