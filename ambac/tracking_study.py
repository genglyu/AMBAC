"""Reproducible delayed-feedback study with matched plant and sensor comparisons."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

from .course import read
from .experiment import save_csv
from .origin_study import write_json
from .retarget import AXES
from .tracking import FIXED, LAYOUTS, OUT, SAMPLE_MS, Trial, trial


def experiments():
    blind = [Trial(load=k, feedback=False) for k in FIXED]
    correct = [Trial(load=k) for k in FIXED]
    redirect = [Trial(load=k, offset_deg=3.0) for k in FIXED]
    timing = [
        replace(t, delay_ms=d, extra_ms=e)
        for d, e in [(80, 0), (80, 320), (80, 640), (80, 800), (0, 800), (160, 800), (240, 800)]
        for t in redirect
    ]
    rand = [k for k in LAYOUTS if k not in FIXED]
    random = [Trial(load=k, offset_deg=a) for a in (0.0, 3.0) for k in rand]
    directions = [
        Trial(load=k, offset_deg=3.0, axis=tuple(AXES)[i % len(AXES)]) for i, k in enumerate(rand)
    ]
    # Equal disturbances in each pair, independent seeds across pairs.
    noise = [
        replace(t, noise_deg=0.005, seed=2471 + len(FIXED) * repeat + i, average=avg)
        for repeat in range(6)
        for i, t in enumerate(redirect)
        for avg in (False, True)
    ]
    check = list(dict.fromkeys(correct + redirect + random + directions))
    refined = [replace(t, refine=2) for t in check]
    return dict(
        fixed=blind + correct + redirect,
        timing=timing,
        random=random,
        directions=directions,
        noise=noise,
        refined=refined,
    )


def sample(job):
    t, record, out = job
    return trial(t, record, out=out)


def describe(rows):
    errors = np.array([r["hold_error_deg"] for r in rows])
    return dict(
        count=len(rows),
        valid=sum(int(x["valid"]) for x in rows),
        passed=sum(int(x["arrived"]) for x in rows),
        median_deg=float(np.median(errors)),
        p95_deg=float(np.percentile(errors, 95)),
        worst_deg=float(max(errors)),
        within_01=sum(int(r["valid"] and r["hold_error_deg"] <= 0.01) for r in rows),
        min_reserve=min(r["reserve"] for r in rows),
        torque_Nm=max(r["requested_torque_Nm"] for r in rows),
        min_gap_m=min(r["min_clearance_m"] for r in rows),
        max_speed_deg_s=max(r["peak_rate_deg_s"] for r in rows),
    )


def summarize(groups, records):
    fields = {}
    for key, cases in groups.items():
        rows = [records[c] for c in cases]
        if key == "fixed":
            for desc, part in [("blind", rows[:9]), ("feedback", rows[9:18]), ("redirect", rows[18:])]:
                fields[desc] = describe(part)
        elif key == "timing":
            fields["timing"] = [
                dict(
                    delay_ms=d,
                    extra_ms=e,
                    **describe([r for r in rows if (r["delay_ms"], r["extra_ms"]) == (d, e)]),
                )
                for d, e in dict.fromkeys((s["delay_ms"], s["extra_ms"]) for s in rows)
            ]
        elif key == "noise":
            fields["raw"] = describe(rows[::2])
            fields["averaged"] = describe(rows[1::2])
            fields["improved_pairs"] = sum(
                int(a["hold_error_deg"] > b["hold_error_deg"])
                for a, b in zip(rows[::2], rows[1::2], strict=True)
            )
        else:
            fields[key] = describe(rows)
    ref = groups["refined"]
    fields["step_error_difference_deg"] = max(
        abs(records[r]["hold_error_deg"] - records[replace(r, refine=1)]["hold_error_deg"]) for r in ref
    )
    fields["status_changes"] = [
        r.name for r in ref if records[r]["arrived"] != records[replace(r, refine=1)]["arrived"]
    ]
    return fields


def benchmark(out):
    # Single-process host measurements are separate from parallel sweeps.
    runs = []
    for t in [Trial(load=k, offset_deg=3.0) for k in ("heavy", "tool", "pack")]:
        s = trial(t, True, out=out)
        data = read(out / (t.name + ".json"))
        runs.extend(
            dict(case=t.name, **{k: v for k, v in x.items() if k != "delta"}) for x in data["history"]
        )
        print(t.name, round(s["median_us"]), round(s["p95_us"]), round(s["max_us"]), "us", flush=True)
    save_csv(out / "compute.csv", runs)
    times = np.array([x["wall_us"] for x in runs]) * 0.001
    stats = dict(
        count=len(runs),
        median_ms=np.median(times),
        p95_ms=np.percentile(times, 95),
        max_ms=times.max(),
        overruns=int(sum(times > SAMPLE_MS)),
    )
    write_json(out / "benchmark.json", stats)
    return stats


def study(out, workers):
    out.mkdir(parents=True, exist_ok=True)
    groups = experiments()
    noise = groups["noise"][4:6]
    visible = groups["fixed"] + noise
    cases = list(dict.fromkeys(c for batch in groups.values() for c in batch))
    if len(set(c.name for c in cases)) != len(cases):
        raise ValueError("Duplicate trial names")
    jobs = [(c, c in visible, out) for c in cases]
    records = {}
    with ProcessPoolExecutor(max_workers=workers) as pool:
        for t, s in zip(cases, pool.map(sample, jobs), strict=True):
            records[t] = s
            if len(records) % 40 == 0:
                print(f"{len(records)} / {len(cases)}", flush=True)
    save_csv(out / "summary.csv", list(records.values()))
    for name, batch in groups.items():
        save_csv(out / (name + ".csv"), [records[t] for t in batch])
    stats = summarize(groups, records)
    write_json(out / "audit.json", stats)
    write_json(
        out / "index.json",
        dict(layouts={k: asdict(v) for k, v in LAYOUTS.items()}, cases=[t.name for t in visible]),
    )
    print("Trials", len(cases), "step-sensitive cases", stats["status_changes"], flush=True)
    benchmark(out)


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("--out", type=Path, default=OUT)
    args.add_argument("--workers", type=int, default=6)
    args.add_argument("--benchmark", action="store_true")
    opt = args.parse_args()
    if opt.benchmark:
        benchmark(opt.out)
    else:
        study(opt.out, opt.workers)


if __name__ == "__main__":
    main()
