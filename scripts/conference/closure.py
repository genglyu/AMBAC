"""Return to the starting joint pose while completing the original rotation.

Calibrate on the development axis only. Candidate screens predict duration.
A separate set of five commissioned simulations judges physical performance.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path
from time import perf_counter

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest, replay
from ambac.twin.control.spline import CLOSED, SETTINGS, candidate
from ambac.twin.control.spline_clearance import Field
from ambac.twin.controller import NoSolution, plan, solve
from ambac.twin.design_data import ORDER
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import DEADLINE, TARGET
from ambac.twin.ms_trim import FLIGHT
from scripts.conference.maneuvers import request
from scripts.conference.media import OUT, export, pack, read

WIDTHS = {"rx78": (5, 8), "zaku": (5, 8), "ball": (12, 18), "zeong": (42, 60), "oggo": (36, 54)}
_arm = None


def tasks():
    for seed in (1, 0, 2, 3):
        for k, widths in WIDTHS.items():
            for n in widths:
                yield k, n, seed
    for seed in range(8):
        for n in (36, 48, 54, 66, 78):
            yield "zeong", n, seed
    for seed in range(4, 8):
        for n in WIDTHS["zeong"]:
            yield "zeong", n, seed


def screen(t):
    global _arm
    k, n, seed = t
    name = k + FLIGHT[k][0]
    job, _, ch, inv = initial(name)
    job = replace(job, target=TARGET, closed=True, search="spline")
    config = replace(SETTINGS[name], knots=n, seed=seed)
    if k == "zeong" and _arm is None:
        _arm = Field.build(inv)
    record = dict(vehicle=k, count=n, seed=seed)
    try:
        trial = candidate(job, ch, inv, recipe=config, field=_arm if k == "zeong" else None)
    except (ValueError, ArithmeticError) as e:
        record["rejected"] = str(e)
    else:
        controls = {j: trial.detail[j] for j in ("offsets_rad", "clock_coefficients")}
        record.update(
            predicted_s=trial.T,
            controls=digest(controls),
            predicted_work_kJ=trial.detail["planned_work_kJ"],
        )
    print(k, n, seed, record.get("predicted_s", record.get("rejected")), flush=True)
    return record


def verify(task):
    dest, k, peers = task
    d = dest / k
    mandate = request(k)
    mandate["options"]["closed"] = True
    if k == "zeong":
        try:
            plan(mandate)
        except NoSolution as e:
            if "time_s" not in str(e):
                raise
            reason = str(e)
        else:
            raise ValueError("Selected trajectory should exceed the deadline")
    else:
        reason = None
    # Same comparison window for all five. Preserve the original 18 s flag.
    mandate["options"]["bounds"]["time_s"] = 90.0
    before = perf_counter()
    solution = solve(mandate)
    elapsed = perf_counter() - before
    report = solution.report
    solution.save(d)
    a, b = report["chosen"], report["refined"]
    evidence = report["weftlark"]
    if not (
        a == report["forecast"]
        and evidence["outcome"] == "success"
        and abs(a["step_s"] - 2 * b["step_s"]) < 1e-10
    ):
        raise ValueError("Unverified choice or integration")
    for peer in peers:
        if replay(d, peer) != evidence:
            raise ValueError("Peer disagreement")
    for row in (a, b):
        if (
            row["stroke"] != "spline-return"
            or row["peak_jet"]
            or row["fuel_kg"]
            or row["path_margin"] < 0.009999
        ):
            raise ValueError("Different turn")
        if np.any(row["offsets_rad"][-1]) or row["coast_s"] < 2 - 1e-9:
            raise ValueError("No return or no coast")
    profile = {j: a[j] for j in ("offsets_rad", "clock_coefficients")}
    z = solution.trajectory
    coast = z["t"] >= a["time_s"] - 1e-8
    returned = float(np.rad2deg(abs(z["qpos"][coast, 7:] - z["qpos"][0, 7:]).max()))
    if returned > 0.001 or z["u"].any() or z["tau"][coast].any():
        raise ValueError("No unpowered return")
    first = read(OUT / f"replay/{k}.json")

    def endpoint(clip):
        q = np.array(clip["q"], dtype=float)
        return float(np.rad2deg(abs(q[0] - q[-1]).max()))

    nominal = {j: v for j, v in a.items() if j not in profile}
    refined = {j: v for j, v in b.items() if j not in profile}
    path = d / "flight.npz"
    bmark = dict(
        job=mandate,
        vehicle=k,
        limit_s=DEADLINE,
        within_18s=bool(a["time_s"] <= DEADLINE + 1e-8),
        deadline_rejection=reason,
        original_deg=endpoint(first["published"]),
        free_deg=endpoint(first["rated"]),
        closed_deg=returned,
        nominal=nominal,
        refined=refined,
        controls=profile,
        record=file_digest(path),
        wall_s=elapsed,
        events=evidence["events"],
        writes=evidence["writes"],
        assessment=evidence["assessment"],
        request=file_digest(d / "request.json"),
        run=evidence["run"],
    )
    pack(dest / f"closed-{k}.json", export(path, "closed", a["time_s"], k))
    write(d / "result.json", bmark)
    print(k, round(a["time_s"], 3), returned, "time limit", reason, flush=True)
    return bmark


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--peer", type=Path, action="append", default=[])
    p.add_argument("--use-screen", type=Path)
    p.add_argument("--screen-only", action="store_true")
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    methods = dict(
        method=file_digest(Path(__file__)),
        solver=file_digest(OUT.parents[1] / "ambac/twin/control/spline.py"),
    )
    with ProcessPoolExecutor(a.workers) as pool:
        if a.use_screen:
            table = read(a.use_screen)
            if any(table.get(k) != v for k, v in methods.items()):
                raise ValueError("Different search")
            rows = table["proposals"]
        else:
            rows = list(pool.map(screen, tasks()))
            write(a.output / "screen.json", dict(**methods, proposals=rows))
        if a.screen_only:
            return
        if list(tasks()) != [(r["vehicle"], r["count"], r["seed"]) for r in rows]:
            raise ValueError("Mismatched search budget")
        results = list(pool.map(verify, [(a.output, k, a.peer) for k in ORDER]))
    for k, r in zip(ORDER, results, strict=True):
        expected = CLOSED[k + FLIGHT[k][0]]
        sub = [s for s in rows if s["vehicle"] == k and "predicted_s" in s]
        best = min(s["predicted_s"] for s in sub)
        if not any(
            s["count"] == expected.knots
            and s["seed"] == expected.seed
            and s["predicted_s"] == best
            and s["controls"] == digest(r["controls"])
            for s in sub
        ):
            raise ValueError(f"No matching proposal for {k} at {best} s")
    write(a.output / "closed.json", dict(**methods, proposals=rows, checks=results))


if __name__ == "__main__":
    main()
