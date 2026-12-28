"""Compare fixed replan schedules on 3-D velocity directions after release.

The initial comparison uses a Fibonacci sphere and a common dwell. The
late series tests that sphere and two coordinate permutations. Only the
last permutation (u) is unseen when choosing the final schedule.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from math import cos, pi, sin, sqrt
from pathlib import Path

from .build import write
from .ms_redirect import Change
from .ms_turn import OUT, permits_edge, simulate, suite, summarize
from .state_study import write_rows

COUNT = 32
RATE = (0.12, -0.38, 0.62)
SPEED = 1.10
STRATEGIES = {"fixed": None, "temporary": 28.0}


def directions():
    for i in range(COUNT):
        z = 1.0 - (2 * i + 1.0) / COUNT
        r = sqrt(1.0 - z**2)
        theta = i * pi * (3.0 - sqrt(5.0))
        yield f"h{i + 1:02d}", tuple(round(SPEED * q, 12) for q in (r * cos(theta), r * sin(theta), z))


GROUPS = {
    "early": "heading",
    "late": "reserve/heading",
    "paired": "via",
    "check": "via/check",
    "margin": "via/margin",
    "direct": "via/direct",
}
VIA = ((17.0, 0.50, 0.50), (16.50, 0.35, -0.50))


def cases(group="early"):
    if group not in GROUPS:
        raise ValueError("Unknown direction study")
    base = suite()["turn"]
    for key, v in directions():
        if group in ("margin", "direct"):
            # Freeze the timings across the two previous spheres and a third
            # unused permutation, never select a separate policy per heading.
            for prefix, vector in (("h", v), ("r", (v[1], v[2], v[0])), ("u", (v[2], v[0], v[1]))):
                c = Change(
                    request_s=30.24,
                    activate_s=30.80,
                    second_v=vector,
                    final_rate=RATE,
                    turn_spread=28.0,
                    finish_s=50.8,
                    delay_s=20.2,
                    via_s=38.8,
                    via=VIA,
                )
                if group == "direct":
                    # Pair only the original 32 directions. The timing,
                    # trim and requested carrier motion remain identical.
                    direct = replace(c, via=None, via_s=None)
                    yield key, "direct", dict(base, change=direct.record())
                    break
                yield prefix + key[1:], "via", dict(base, change=c.record())
            continue
        if group != "early":
            from .ms_inbound import reserve

            if group == "check":
                # Rotate the entire Fibonacci set onto different, unseen axes.
                v = v[1], v[2], v[0]
            c = Change(request_s=30.24, activate_s=30.8, second_v=v, final_rate=RATE, turn_spread=28.0)
            if group == "late":
                yield key, "reserve", dict(base, change=reserve(c).record())
            else:
                timed = replace(c, finish_s=43.60, delay_s=16.20)
                via = replace(timed, via_s=38.8, via=VIA)
                if group == "paired":
                    yield key, "timed", dict(base, change=timed.record())
                yield key, "via", dict(base, change=via.record())
            continue
        for mode, spread in STRATEGIES.items():
            change = Change(second_v=v, final_rate=RATE, turn_spread=spread)
            yield key, mode, dict(base, change=change.record())


def run(args):
    key, mode, job, archive, root = args
    path = root / key / mode
    path.mkdir(exist_ok=True, parents=True)
    write(path / "input.json", job)
    outcomes = []
    for dt, label in ((0.01, "result"), (0.005, "refined")):
        detailed = (
            label == "result"
            and key in ("h01", "h15", "u01", "u15")
            and mode in ("timed", "via", "direct")
            and root.name != "check"
        )
        result = simulate(job, dt, archive, path if detailed else None)
        write(path / (label + ".json"), result)
        outcomes.append(result["new_order_pass"])
    print(key, mode, *outcomes, flush=True)


def gather(root, group="early"):
    rows = []
    for key, mode, job in cases(group):
        path = root / key / mode
        req, a, b = [
            json.loads((path / (name + ".json")).read_text()) for name in ("input", "result", "refined")
        ]
        if req != json.loads(json.dumps(job)):
            raise ValueError(f"Stale command at {key}/{mode}")
        if not all(d["change_applied"] for d in (a, b)):
            raise ValueError(f"Command not applied at {key}/{mode}")
        runs = (a, b)
        hands = [h for r in runs for h in r["hands"].values()]
        via_errors = [e for r in runs for e in (r["change"].get("via_error_m") or [])]
        exposure = [r["skin"]["exposure"] for r in runs]
        rows.append(
            dict(
                mode=mode,
                **dict(zip(("vx", "vy", "vz"), req["change"]["second_v"], strict=True)),
                **summarize(key, a, b),
                achieved=all(d["new_order_pass"] for d in runs),
                clearance_both=min(d["cables"]["clearance_m"] for d in runs),
                cables_both=all(d["cables"]["ok"] and d["swept"]["clear"] for d in runs),
                plume_or_contact=any(d["skin"]["hits"] for d in runs),
                statuses="/".join(d["status"] for d in runs),
                captured_both=all("capture_s" in h for h in hands),
                ready_both=all(d["status"] == "ready" for d in runs),
                via_error_m=max(via_errors, default=None),
                worst_entry_mm=max(
                    (h["arrival"]["radial_m"] * 1000 for h in hands if "arrival" in h),
                    default=None,
                ),
                peak_tension_N=max(d["max_tension_N"] for d in runs),
                peak_braid_deg=max(d["cables"]["max_turn_deg"] for d in runs),
                peak_bend_deg=max(
                    max(h["max_guide_deg"], h["max_eye_deg"])
                    for d in runs
                    for h in d["cables"]["sides"].values()
                ),
                # Eligibility alone cannot grant a mechanical lock. Only
                # count an additional pass after a dedicated brief run.
                brief_eligible_both=all(
                    d["route_ok"] and d["swept"]["clear"] and permits_edge(d["skin"]) for d in runs
                ),
                max_jet_s=max(e["jet_s"] for e in exposure),
                max_full_s=max(e["full_s"] for e in exposure),
                max_fraction=max(e["peak_fraction"] for e in exposure),
                core_or_protected=any(e["core_or_protected"] for e in exposure),
            )
        )
    write_rows("summary", rows, root)
    for mode in dict.fromkeys(r["mode"] for r in rows):
        selected = [r for r in rows if r["mode"] == mode]
        print(mode, sum(r["achieved"] for r in selected), "/", len(selected))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path)
    p.add_argument("--output", type=Path)
    mode = p.add_mutually_exclusive_group()
    for flag, helptext in (
        ("late", "Switch at 30.8 s with re-timed valve cutoffs"),
        ("paired", "Pair the same longer deadline with and without a waypoint"),
        ("check", "Check the waypoint on a separate rotated direction set"),
        ("margin", "Use a 20 s change on the previous 64 directions and 32 new ones"),
        ("direct", "Pair the first 32 directions at 20 s without re-extension"),
    ):
        mode.add_argument("--" + flag, dest="group", action="store_const", const=flag, help=helptext)
    p.set_defaults(group="early")
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--summarise", action="store_true")
    a = p.parse_args()
    root = a.output or OUT / GROUPS[a.group]
    if not a.summarise:
        if not a.archive:
            p.error("Supply --archive to verify the moving meshes.")
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(run, [(*item, a.archive, root) for item in cases(a.group)]))
    gather(root, a.group)


if __name__ == "__main__":
    main()
