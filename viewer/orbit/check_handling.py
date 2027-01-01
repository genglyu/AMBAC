"""Replay flight controls on the five registered installations and compare input scripts.

The optional comparator is read from a pinned Git commit. Both controllers
use the same installed motion tables and the same current URDF.
No recorded output is used as an input to either controller.
"""

from __future__ import annotations

import argparse
import io
import json
import random
import subprocess
import tarfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from statistics import mean, median
from tempfile import TemporaryDirectory

from .qualify import FLEET, HERE, sha

REFERENCE = "552e694d10b977f52e02cb07b27caf9c7e28af7a"
TRAINING = 39113
CHECK = 79475
HOLDOUT = 23611
ROOT = HERE.parents[1]


def read(path):
    return json.loads(path.read_text())


def save(path, value):
    path.write_text(json.dumps(value, indent=1, ensure_ascii=False, allow_nan=False) + "\n")


def sweeps():
    # The first 16 per vehicle are also run by check_handling.mjs.
    common = [
        (30, 0.6),
        (90, 2),
        (-90, 2),
        (-30, 0.6),
        (15, 0.6),
        (60, 1.2),
        (45, 0.7),
        (10, 0.2),
        (90, 0.5),
        (90, 1.5),
        (30, 0.5, 1),
        (90, 2, 1),
        (-30, 0.6, 1),
        (-90, 2, 1),
        (45, 1, 0.5),
        (90, 2, 0.5),
    ]
    cases = [
        dict(group="standard", degrees=a[0], seconds=a[1], pitch=a[2] if len(a) > 2 else 0, hz=60)
        for a in common
    ]
    r = random.Random(TRAINING)
    for a in (
        8,
        12,
        15,
        18,
        22,
        26,
        30,
        34,
        38,
        42,
        45,
        51,
        55,
        59,
        62,
        65,
        70,
        73,
        76,
        78,
        81,
        85,
        88,
        90,
    ):
        cases.append(
            dict(
                group="development",
                degrees=a * r.choice([-1, 1]),
                seconds=round(r.uniform(a / 140, a / 42), 2),
                pitch=r.choice([0, 0, 0.25, 0.45, 0.72, 1, 1]),
                hz=r.choice([30, 40, 60, 120]),
            )
        )
    for label, seed in (("regression", CHECK), ("holdout", HOLDOUT)):
        r = random.Random(seed)
        for _ in range(64):
            cases.append(
                dict(
                    group=label,
                    degrees=r.choice([-1, 1]) * r.randint(8, 90),
                    seconds=r.randrange(19, 255) / 120,
                    pitch=r.choice([0, 0, 1, 1, round(r.uniform(-1, 1), 2)]),
                    hz=r.choice([30, 40, 60, 120]),
                )
            )
    return cases


def inputs(model):
    return {
        "model": sha(model),
        "scripts": {
            f.name: sha(f)
            for f in sorted(HERE.iterdir())
            if f.suffix in (".js", ".mjs", ".css", ".html", ".json")
        },
    }


def reference_source(directory, revision):
    """Old motion tables refer to different ankle limits and model digests."""
    data = subprocess.check_output(["git", "archive", revision, "viewer/orbit/*.js"], cwd=ROOT)
    with tarfile.open(fileobj=io.BytesIO(data)) as archive:
        archive.extractall(directory, filter="data")
    for table in HERE.glob("*.json"):
        (Path(directory) / "viewer/orbit" / table.name).symlink_to(table.resolve())
    # A work directory in /tmp does not inherit the repository's ESM
    # package type or the installed Three.js dependency.
    (Path(directory) / "node_modules").symlink_to(ROOT / "node_modules", target_is_directory=True)
    (Path(directory) / "package.json").write_text('{"type":"module"}\n')
    return Path(directory) / "viewer/orbit"


def simulate(model, out, jobs, geometry, paired):
    out.mkdir(parents=True)
    source = inputs(model)
    cases = sweeps()
    save(out / "goals.json", cases)
    if geometry:
        (out / "poses").mkdir()
    for sub in ("handling", "tempo", "sweep", "reference", "logs"):
        (out / sub).mkdir()

    def run(task):
        name, script, *arguments = task
        with (out / "logs" / (name + ".log")).open("w") as log:
            done = subprocess.run(
                ["node", HERE / (script + ".mjs"), model, *arguments],
                stdout=log,
                stderr=subprocess.STDOUT,
                cwd=ROOT,
            )
        if done.returncode:
            raise RuntimeError(f"Check {log.name}")
        print(name, flush=True)

    with TemporaryDirectory(dir=out, prefix="reference-") as directory:
        if paired:
            reference_source(directory, REFERENCE)
        paths = [out / "poses"] if geometry else []
        work = []
        for test in ("handling", "tempo"):
            for k in FLEET:
                work.append(
                    (
                        test + "-" + k,
                        "check_" + test,
                        k,
                        out / test / (k + ".json"),
                        *(paths if test == "handling" else []),
                    )
                )
        for k in FLEET:
            for label, controller in (("sweep", HERE), ("reference", Path(directory) / "viewer/orbit")):
                if label == "reference" and not paired:
                    continue
                work.append(
                    (
                        label + "-" + k,
                        "check_sweeps",
                        k,
                        out / "goals.json",
                        out / label / (k + ".json"),
                        controller,
                        *(paths if label == "sweep" else []),
                    )
                )
        with ThreadPoolExecutor(max_workers=jobs) as workers:
            list(workers.map(run, work))
    if geometry:
        from .check_paths import check_paths

        report = check_paths(out / "poses", ["rx78", "zaku"], jobs)
        collisions = {k: v["collisions"] for k, v in report.items() if v["collisions"]}
        print("FCL", len(report), "paths", len(collisions), "with contact", flush=True)
        assert not collisions, list(collisions)[:10]
    assert source == inputs(model)
    save(
        out / "signature.json",
        dict(
            **source,
            goals=sha(out / "goals.json"),
            reference=REFERENCE if paired else None,
            geometry=geometry,
        ),
    )


def time_stats(rows, field, timeout):
    passed = [x[field] for x in rows if x[field] is not None]
    assert all(0 < x <= timeout for x in passed)
    return dict(
        attempted=len(rows),
        completed=len(passed),
        mean_success_s=mean(passed) if passed else None,
        median_success_s=median(passed) if passed else None,
        max_success_s=max(passed, default=None),
        mean_with_timeout_s=mean(x[field] or timeout for x in rows) if rows else None,
    )


def follow_stats(rows):
    result = time_stats(rows, "elapsed", 60)
    if rows:
        result["mean_with_timeout_s"] = mean(
            r["elapsed"] or (60 if r["command"] == "trim" else 18) for r in rows
        )
    return result


def coasting(rows):
    group = [x for x in rows if x.get("online")]
    active = [x["online"] for x in group if not x["online"]["already_quiet"]]
    return dict(
        attempted=len(rows),
        below_speed_threshold=len(rows) - len(group),
        already_quiet=len(group) - len(active),
        spin=time_stats(active, "held", 20),
        max_dv_m_s=max(x["online"]["dv"] for x in group),
        max_path_error_m=max(x["online"]["dx"] for x in group),
        max_final_deg_s=max(x["online"]["final_spin"] for x in group),
        refitted=sum(bool(x["refits"]) for x in active),
    )


def spin_pairs(rows):
    pairs = [x for x in rows if x.get("fixed") and not x["online"]["already_quiet"]]
    both = [x for x in pairs if x["fixed"]["held"] and x["online"]["held"]]

    def score(label):
        return dict(
            **time_stats([x[label] for x in pairs], "held", 20),
            paired_mean_s=mean(x[label]["held"] for x in both),
            paired_impulse_Ns_per_kg=mean(x[label]["impulse_per_kg"] for x in both),
            paired_positive_J=mean(x[label]["positive_J"] for x in both),
        )

    return dict(
        eligible=len(pairs),
        both=len(both),
        online_faster=sum(x["online"]["held"] < x["fixed"]["held"] for x in both),
        fixed=score("fixed"),
        online=score("online"),
    )


def sweep_stats(rows):
    return dict(
        **time_stats(rows, "settled", 18),
        overloads=sum(r["power_violations"] for r in rows),
        unsafe=sum(not r["safe"] for r in rows),
        continued=sum(r["continued"] for r in rows),
        # Count a label at most once per sweep. Several can occur during
        # one turn. Legacy builds did not label their decisions.
        source_presence={
            label: sum(label in r["sources"] for r in rows)
            for label in sorted({s for r in rows for s in r["sources"]})
        },
        no_source_label=sum(not r["sources"] for r in rows),
        mean_longest_pause_s=mean(r["pause"] for r in rows),
        mean_first_6s_deg=mean(r["mean_error"] for r in rows),
    )


def compared(actual, base):
    result = {"current": sweep_stats(actual)}
    if base:
        matched = [(a, b) for a, b in zip(actual, base, strict=True) if a["settled"] and b["settled"]]
        result.update(
            reference=sweep_stats(base),
            paired=len(matched),
            faster=sum(a["settled"] < b["settled"] - 1e-7 for a, b in matched),
            slower=sum(a["settled"] > b["settled"] + 1e-7 for a, b in matched),
            gained=sum(
                bool(a["settled"]) and not b["settled"] for a, b in zip(actual, base, strict=True)
            ),
            lost=sum(bool(b["settled"]) and not a["settled"] for a, b in zip(actual, base, strict=True)),
        )
    return result


def summarize(model, out):
    sig = read(out / "signature.json")
    for k, v in inputs(model).items():
        assert sig[k] == v, k
    assert sig["goals"] == sha(out / "goals.json") and read(out / "goals.json") == sweeps()
    fleet = read(model)["vehicles"]
    logs = {k: read(out / "handling" / (k + ".json")) for k in FLEET}

    def all_rows(field):
        return [x for d in logs.values() for x in d[field]]

    runs = {k: read(out / "sweep" / (k + ".json")) for k in FLEET}
    baseline = {k: read(out / "reference" / (k + ".json")) for k in FLEET} if sig["reference"] else {}
    geometry = None
    if sig["geometry"]:
        checks = read(out / "poses/audit.json")
        assert checks and not any(v["collisions"] for v in checks.values())
        geometry = dict(paths=len(checks), frames=sum(v["frames"] for v in checks.values()), contacts=0)
    goals = sweeps()
    details = {}
    for k, d in logs.items():
        assert d["key"] == k and d["urdf"] == fleet[k]["urdfHash"]
        assert [len(d[f]) for f in ("launch", "prep", "sight", "turn", "stop", "coast", "next")] == [
            4,
            8,
            6,
            16,
            34,
            112 if k in ("rx78", "zaku") else 48,
            64 if k in ("rx78", "zaku") else 0,
        ]
        for data in [runs[k], *([baseline[k]] if baseline else [])]:
            assert len(data) == len(goals)
            assert all(row.items() <= record.items() for row, record in zip(goals, data, strict=True))
        assert all(x["gain"] > 0 for x in d["sight"])
        assert all(x["held"] for x in d["stop"])
        assert all(x["settled"] and x["safe"] for x in d["turn"])
        # Keep timeouts in both the denominator and the failure ledger.
        # Time-to-success excludes these rows. The original observation
        # windows are 18 s (most follow-ups) and 60 s (preparation).
        assert all(
            x["elapsed"] is None or 0 < x["elapsed"] <= (60 if x["command"] == "trim" else 18)
            for x in d["next"]
        )
        assert len(d["equipped"]) == (48 if k in ("rx78", "zaku") else 0)
        assert all(x["result"] == "primed" and x["total"] and x["duration_s"] > 0 for x in d["prep"])
        details[k] = dict(
            urdf=d["urdf"],
            launch=d["launch"],
            burst=d["burst"],
            preparation=d["prep"],
            sight=d["sight"],
            low=time_stats(d["stop"], "held", 65),
            high=coasting(d["coast"]),
            after_spin=follow_stats(d["next"]),
            equipped=len(d["equipped"]),
            holdout=sweep_stats([r for r in runs[k] if r["group"] == "holdout"]),
        )
    mixed = all_rows("coast")
    all_sweeps = [r for group in runs.values() for r in group]
    comparison = {}
    for label in dict.fromkeys(x["group"] for x in goals):
        comparison[label] = compared(
            [r for r in all_sweeps if r["group"] == label],
            [r for group in baseline.values() for r in group if r["group"] == label],
        )
    tempo = [r for k in FLEET for r in read(out / "tempo" / (k + ".json"))]
    bank = read(HERE / "pulses.json")
    pure = sum(not x["impulse"] for b in bank.values() for x in b["poses"])
    assert len(tempo) == 3 * pure and all(r["ok"] and r["actual"] == 0 for r in tempo)
    nominal = [r for r in tempo if r["pace"] == 1]
    powered = [x for b in bank.values() for x in b["poses"] if x.get("from")]
    seeds = {
        x["sample"]: x for b in bank.values() for x in b["poses"] if x["impulse"] and not x.get("from")
    }
    assert all(0 < r["price"]["1"][0] < seeds[r["from"]]["price"]["1"][0] for r in powered)
    low = all_rows("stop")
    return dict(
        version="ambac.controls.1",
        model_sha256=sig["model"],
        reference=sig["reference"],
        reference_tables="current URDF, shared motion libraries",
        controller_sha256=sig["scripts"],
        seed=dict(development=TRAINING, regression=CHECK, holdout=HOLDOUT),
        integration_hz=120,
        quiet_time_s=0.5,
        quiet_deg=0.5,
        quiet_deg_s=0.5,
        sweep_timeout_s=18,
        drift_release_m_s=1,
        high_speed_test_threshold_m_s=0.25,
        high_speed_timeout_s=20,
        low_speed_timeout_s=65,
        geometry=geometry,
        vehicles=details,
        low=dict(
            **time_stats(low, "held", 65),
            max_distance_m=max(x["distance"] for x in low),
            peak_residual_m_s=max(x["residual"] for x in low),
        ),
        high=coasting(mixed),
        paired_braking={
            label: spin_pairs([r for r in mixed if r["holdout"] == held])
            for label, held in (("development", False), ("holdout", True))
        },
        spin_timeouts=[
            dict(
                vehicle=k,
                **{field: r[field] for field in ("kind", "right", "fast", "time", "holdout")},
                final_spin=r["online"]["final_spin"],
            )
            for k, d in logs.items()
            for r in d["coast"]
            if r.get("online") and not r["online"]["already_quiet"] and r["online"]["held"] is None
        ],
        follow_timeouts=[
            dict(vehicle=k, **r) for k, d in logs.items() for r in d["next"] if r["elapsed"] is None
        ],
        follow_through=follow_stats(all_rows("next")),
        sweeps=comparison,
        tempo=dict(
            plays=len(tempo),
            unpowered=pure,
            fastest_shortened=sum(x["seconds"] < x["uniform"] for x in nominal),
            uniform_mean_s=mean(x["uniform"] for x in nominal),
            retimed_mean_s=mean(x["seconds"] for x in nominal),
            max_power_ratio=max(x["power"] for x in tempo),
            max_error_deg=max(x["error"] for x in tempo),
        ),
        powered=dict(
            seeds=len(seeds),
            attempts=sum(b["stats"].get("retimed", {}).get("proposed", 0) for b in bank.values()),
            accepted=sum(b["stats"].get("retimed", {}).get("passed", 0) for b in bank.values()),
            faster=len(powered),
            paired_before_s=mean(seeds[r["from"]]["price"]["1"][0] for r in powered),
            paired_after_s=mean(r["price"]["1"][0] for r in powered),
        ),
        failures=[dict(vehicle=k, **r) for k, group in runs.items() for r in group if not r["settled"]],
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("model", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--jobs", type=int, default=6)
    cli.add_argument("--geometry", action="store_true")
    cli.add_argument("--compare", action="store_true")
    cli.add_argument("--summarize", action="store_true")
    args = cli.parse_args()
    if not args.summarize:
        simulate(args.model.resolve(), args.out.resolve(), args.jobs, args.geometry, args.compare)
    result = summarize(args.model, args.out)
    save(args.out / "controls.json", result)
    print(result["sweeps"]["holdout"], "misses", len(result["failures"]))


if __name__ == "__main__":
    main()
