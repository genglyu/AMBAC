"""Select and independently re-integrate zero-propellant, no-pause retargets.

The four methods share exactly the same original movement, elapsed time
and 100 kNm / 90°/s limits. A completed original command plus a new transfer
is a separate comparator. It is never counted as a successful in-flight edit.
"""

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from math import isfinite

import numpy as np

from .course import read
from .curved import Curve
from .experiment import save_csv
from .origin_study import write_json
from .origin_verify import bound_gap
from .overlap import Overlay
from .retarget import OUT, Window, archive, clearance_bound, target_vector, window_at
from .spatial import quaternion, rotation


def table(file):
    with (OUT / file).open(encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def candidates():
    groups = {}
    for method, file in (("tail", "summary.csv"), ("overlap", "overlay.csv"), ("curve", "curves.csv")):
        for a in table(file):
            name = a.get("request") or a["name"].rsplit("_", 1)[0]
            a["type"] = method
            groups.setdefault(name, []).append(a)
    return groups


def use(window, variant, proposal):
    if variant == "curve":
        return Curve(window, proposal["stats"]["extra_s"], proposal["knots"])
    if variant == "overlap":
        return Overlay(window, proposal["stats"]["extra_s"])
    return window


def command(request, item):
    path = OUT / "paths" / (item["name"] + ".json")
    if item["type"] == "curve":
        return read(path)["plan"]
    source = OUT / (item["name"] + ".json")
    if source.exists():
        return read(source)["proposal"]
    w = window_at(request["fraction"], request["nominal_s"])
    extra = float(item["extra_s"])
    v = target_vector(request["unit_axis"], request["angle_deg"])
    if item["type"] == "overlap":
        w = Overlay(w, extra)
    return w.proposal(v, float(item["share"]), extra, n=800)


@lru_cache(maxsize=2)
def dense_at(fraction, nominal):
    return Window(fraction, nominal, steps=4000)


def check(job):
    case, items, wait = job
    t = case["fraction"]
    active = [a for a in items if float(a["share"]) == 1.0]
    active.sort(key=lambda a: (float(a["total_s"]), float(a["work_J"])))
    errors = []
    for item in active:
        name = item["name"]
        p = command(case, item)
        method = item["type"]
        w = use(window_at(t, case["nominal_s"]), method, p)
        high = use(dense_at(t, case["nominal_s"]), method, p)
        try:
            s, r, h = w.verify(p)
            ref, _, _ = high.verify(p)
            shift = target_vector(case["unit_axis"], case["angle_deg"])
            err = (w.old.inv() * rotation(p["goal"])).as_rotvec() - shift
            if np.linalg.norm(err) > 1.0e-8 or s["propellant_kg"] or ref["propellant_kg"]:
                raise AssertionError("Wrong target or propellant consumed")
            if abs(s["work_J"] - ref["work_J"]) > max(0.0002 * s["work_J"], 50.0):
                raise AssertionError("Work changed on refinement")
            lower = (
                w.bound(p["delta"], s["clearance_m"])
                if method == "curve"
                else clearance_bound(w, p["delta"], s["clearance_m"])
            )
            s.update(tail_bound_m=lower, step_refinement_deg=ref["hold_error_deg"])
            # Compact measured channels for the single-file viewer. Full
            # commands and exact metrics are stored independently.
            frames = dict(hold=h)
            for i, run in enumerate(r):
                a = run.data
                ix = np.unique(
                    np.rint(np.linspace(0, len(a["t"]) - 1, 71 if not i else 115)).astype(int)
                )
                for col in ("t", "qpos", "qvel", "integral", "power", "jet_force"):
                    frames[f"{i}_{col}"] = a[col][ix]
            (OUT / "verified").mkdir(exist_ok=True, parents=True)
            np.savez_compressed(OUT / "verified" / (case["id"] + ".npz"), **frames)
            if method == "curve":
                archive(name, w, shift, p, s, r, h, OUT)
            write_json(
                OUT / "verified" / (case["id"] + ".json"),
                dict(
                    method=method,
                    name=name,
                    request=case["id"],
                    proposal=p,
                    old_goal=list(quaternion(w.old)),
                    stats=s,
                    refinement=ref,
                ),
            )
            best = min(
                items, key=lambda a: (float(a["total_s"]), float(a["propellant_kg"]), float(a["work_J"]))
            )
            return dict(
                request=case["id"],
                axis=case["axis"],
                angle_deg=case["angle_deg"],
                method=method,
                name=name,
                wait_s=float(wait["total_s"]),
                wait_work_J=float(wait["work_J"]),
                fastest_sample_s=float(best["total_s"]),
                fastest_sample_kg=float(best["propellant_kg"]),
                work_delta_J=abs(s["work_J"] - ref["work_J"]),
                **s,
            ), errors
        except (ValueError, AssertionError) as e:
            errors.append(dict(request=case["id"], name=name, error=str(e)))
    return None, errors + [dict(request=case["id"], error="No certified in-flight correction")]


def evaluate(file):
    """Verify a single frozen command, with no path search."""
    rec = read(file)
    a = rec["stats"]
    w = Window(a["switch_fraction"], a["nominal_s"], steps=4000)
    z = use(w, rec["method"], rec["proposal"])
    s, _, _ = z.verify(rec["proposal"])
    if s["hold_error_deg"] > 0.001 or abs(s["work_J"] - a["work_J"]) > max(50.0, a["work_J"] * 0.0002):
        raise AssertionError(f"Replay changed the result for {rec['request']}")
    return s["hold_error_deg"]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--replay", action="store_true")
    a = p.parse_args()
    requests = read(OUT / "attempts.json")
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        if a.replay:
            files = [OUT / "verified" / (x["id"] + ".json") for x in requests]
            print(f"{len(files)} replays, worst hold error {max(pool.map(evaluate, files))} deg")
            return
        groups = candidates()
        waits = {x["name"][5:]: x for x in table("wait.csv")}
        jobs = [(r, groups.get(r["id"], []), waits[r["id"].rsplit("_", 1)[0]]) for r in requests]
        data = list(pool.map(check, jobs))
    rows = [x for x, _ in data if x]
    failures = [e for _, bad in data for e in bad]
    write_json(OUT / "audit_errors.json", failures)
    save_csv(OUT / "verified.csv", rows)
    count = len(rows)
    original = window_at(0.35, 3.2)
    bound = bound_gap(original.m, original.p, 0.072)
    summary = dict(
        verified=count,
        requests=len(requests),
        nominal_bound_m=bound["gap_lower_m"],
        before_deadline=sum(x["extra_s"] < 1.0e-6 for x in rows),
        faster_than_wait=sum(x["total_s"] < x["wait_s"] for x in rows),
        faster_with_rcs=sum(
            x["fastest_sample_s"] < x["total_s"] - 0.001 and x["fastest_sample_kg"] > 0 for x in rows
        ),
    )
    for key in (
        "hold_error_deg",
        "hold_omega_deg_s",
        "step_refinement_deg",
        "peak_torque_Nm",
        "peak_rate_deg_s",
        "extra_s",
        "work_delta_J",
        "position_jump_rad",
        "rate_jump_rad_s",
        "accel_jump_rad_s2",
        "propellant_kg",
    ):
        summary[key] = max(x[key] for x in rows)
    for key in ("tail_bound_m", "reserve", "clearance_m"):
        summary[key] = min(x[key] for x in rows)
    if not all(isfinite(x) for x in summary.values()):
        raise ValueError("Non-finite telemetry")
    write_json(OUT / "audit.json", summary)
    print(summary)
    if count != len(requests):
        raise SystemExit("Some requests failed; see audit_errors.json")


if __name__ == "__main__":
    main()
