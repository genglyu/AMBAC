"""Screen requested re-extension paths and fly through declined commands."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from .common import D2R
from .ms_heading import cases
from .ms_lines import norm, segment_gap
from .ms_redirect import Redirect, Splice, amend
from .ms_turn import OUT, one, parse
from .state_study import write_rows


def plant(job):
    task, cfg = parse(job)
    return Redirect(task, 0.01, cfg, job["change"])


def negatives():
    job = next(cases("margin"))[2]
    sim = plant(job)
    c = job["change"]
    # Exchange the guide points at the far end. The two reference chords
    # then meet exactly at their midpoints at the requested waypoint.
    cross = [
        tuple(h.route.basis.T @ (other.guide + [12.0, 0.0, -10.0] - h.mount @ h.eye - h.arm))
        for h, other in zip(sim.hands, sim.hands[::-1], strict=True)
    ]
    return {
        "cross": dict(job, change=dict(c, via=cross)),
        "bend": dict(
            job,
            change=dict(
                c, request_s=26.24, activate_s=26.8, via_s=56.0, via=((4.0, 0.70, -0.90), c["via"][1])
            ),
        ),
        "reach": dict(job, change=dict(c, via=((38.0, 0.0, 0.0), c["via"][1]))),
    }


def sample(job):
    """Find a witness on the rejected reference, independent of subdivision."""
    sim = plant(job)
    order = sim.change_order
    path = Splice(sim, order)
    t = np.linspace(order.activate_s, order.via_s, 10001)
    ends = []
    for h, point in zip(sim.hands, order.via, strict=True):
        plan = amend(h, path, delay=order.delay_s, via=(order.via_s, point))
        Q = Rotation.from_matrix(h.mount) * Rotation.from_rotvec(plan.correction[0](t))
        ends.append(plan.inbound[0](t) + Q.apply(h.eye))
    left, right = sim.hands
    delta = ends[0] - left.guide
    lengths = norm(delta)
    bend = np.arccos(np.clip((delta @ left.direction) / lengths, -1.0, 1.0)) / D2R
    return dict(
        target_gap_axis_m=float(segment_gap(left.guide, ends[0][-1], right.guide, ends[1][-1])),
        target_guide_deg=float(bend[-1]),
        max_guide_deg=float(bend.max()),
        peak_s=float(t[bend.argmax()]),
        target_length_m=float(lengths[-1]),
    )


def certificates():
    rows = []
    for group in ("paired", "check", "margin"):
        for key, mode, job in cases(group):
            if mode != "via":
                continue
            sim = plant(job)
            tic = perf_counter()
            sim.prepare()
            ms = (perf_counter() - tic) * 1000.0
            if not sim.screen or not sim.screen["ok"]:
                raise ValueError(f"Nominal waypoint did not pass the request screen at {group}/{key}")
            parts = sim.screen["sides"].values()
            rows.append(
                dict(
                    group=group,
                    id=key,
                    certified=True,
                    pieces=sum(p["pieces"] for p in parts),
                    min_median_m=min(p["min_median_m"] for p in parts),
                    max_length_m=max(p["max_length_m"] for p in parts),
                    max_guide_deg=max(p["max_guide_deg"] for p in parts),
                    max_eye_deg=max(p["max_eye_deg"] for p in parts),
                    plan_with_screen_ms=ms,
                )
            )
    return rows


def gather(root):
    rows = []
    with np.load(OUT / "turn/flight.npz") as raw:
        for key, job in negatives().items():
            folder = root / key
            req, a, b = [
                json.loads((folder / (n + ".json")).read_text()) for n in ("input", "result", "refined")
            ]
            if req != json.loads(json.dumps(job)):
                raise ValueError("Unexpected test request")
            for result in (a, b):
                if (
                    result["change_applied"]
                    or result["new_order_pass"]
                    or not result["strict_pass"]
                    or result["change"]["blocked_reference"]["ok"]
                    or "lock" not in result
                ):
                    raise ValueError("Unsafe or failed fallback")
            with np.load(folder / "flight.npz") as f:
                same = set(raw.files) == set(f.files) and all(np.array_equal(raw[k], f[k]) for k in raw)
                if not same:
                    raise ValueError("A deferred change modified the flight history")
            rows.append(
                dict(
                    id=key,
                    declined=True,
                    previous_pass=True,
                    identical_arrays=len(raw.files),
                    **sample(job),
                    lock_s=a["duration_s"],
                    half_s=b["duration_s"],
                )
            )
    write_rows("summary", rows, root)
    print(len(rows), "declined with exact fallback")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path)
    p.add_argument("--workers", type=int, default=3)
    p.add_argument("--output", type=Path, default=OUT / "via/guard")
    p.add_argument("--summarise", action="store_true")
    a = p.parse_args()
    if not (a.archive or a.summarise):
        p.error("Provide --archive to check the three fallback flights")
    a.output.mkdir(parents=True, exist_ok=True)
    if not a.summarise:
        write_rows("bounds", certificates(), a.output)
        tests = [(k, job, a.archive, a.output, False) for k, job in negatives().items()]
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(one, tests))
    gather(a.output)


if __name__ == "__main__":
    main()
