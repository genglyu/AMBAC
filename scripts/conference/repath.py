"""Replan the 22 late shape paths. Keep the original clocks as a separate reference."""

import argparse
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import numpy as np

from ambac.twin.control import repath
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.spline_clearance import Field
from ambac.twin.control.spline_clock import Curve, retime
from ambac.twin.control.tracking import Candidate, Oriented, evaluate
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_trim import FLIGHT
from scripts.conference.atlas_data import check_pair
from scripts.conference.media import OUT, pack, read

DATA = OUT / "data"
PATH = DATA / "repath.json"
FIRST = dict(order=8, reg=1e-5, sharp=1.0, rounds=4)
SECOND = dict(order=20, reg=1e-6, sharp=1.4, rounds=5)


@lru_cache(maxsize=1)
def cases():
    rows = read(DATA / "atlas.json")["vehicles"]
    late = {
        f"{key}-{r['axis']:02}": r["limbs"]["quick"]["ticks"]
        for key, group in rows.items()
        for r in group
        if r["limbs"]["quick"]["ticks"] > 450
    }
    if set(late) != set(read(DATA / "waypoints.json")["records"]) or len(late) != 22:
        raise ValueError("Unexpected challenge set")
    return late


def settings():
    return dict(
        sources={s: file_digest(DATA / (s + ".json")) for s in ("atlas", "waypoints", "shapes")},
        method=file_digest(Path(repath.__file__)),
        runner=file_digest(Path(__file__)),
        first=FIRST,
        second=SECOND,
        final_knots=84,
        initial="registered winner",
        guard_rad=0.023,
        requested_deg=30,
    )


@lru_cache(maxsize=1)
def field():
    *_, inv = initial("zeong" + FLIGHT["zeong"][0])
    return Field.build(inv)


def forward(name, task, x):
    req, rig, ch, _ = initial(name)
    req = replace(req, target=task.goal, bounds=dict(min_margin=0.01), search="spline")
    curve = Curve(task.inv, task.goal, x)
    schedule = retime(task.inv, curve, count=126, limit=task.opts.limit)
    timed = schedule.path
    motion = Oriented(timed, ch.x.R, ch.x.com)
    c = Candidate("ambac-spline", rig, motion, timed.seconds(), 0, True, 12, {})
    pair = []
    for fine in (False, True):
        row, z = evaluate(req, ch, c, fine=fine)
        if z["u"].any() or z["tau"][z["t"] >= c.T - 1e-8].any():
            raise ArithmeticError("Unexpected actuation")
        pair.append(row)
    ticks = round(c.T * 25)
    check_pair(pair, ticks, limb=True)
    return dict(
        ticks=ticks,
        clock_coefficients=timed.c.tolist(),
        readings=pair,
        clearance_m=task.check.penalty(x, task.fine[0])[2],
    ), z


def run(folder, key, native=True):
    if key not in cases():
        raise ValueError("Outside the registered late set")
    path = folder / (key + ".json")
    if path.exists():
        check(key, read(path))
        return
    tag, i = key.split("-")
    nominal = read(DATA / "shapes.json")["trajectories"][key]
    start = np.asarray(nominal["offsets_rad"])
    record = dict(
        key=key,
        input=digest(nominal),
        original_ticks=cases()[key],
        stages=[],
        version=digest(settings()),
    )
    options = dict(field=field() if tag == "zeong" else None, native=native)
    for n, params in [(len(start), FIRST), (84, SECOND)]:
        if record["stages"]:
            start = repath.refit(start, n)
        task = repath.Repath(tag, int(i), start, **options)
        x = task.propose(**params)
        start = x if x is not None else task.guess
        record["stages"].append(
            dict(knots=n, history=task.record, offsets_rad=start.tolist(), corrected=x is not None)
        )
    name = tag + FLIGHT[tag][0]
    if x is None:
        record.update(passed=False, reason="No corrected endpoint or clearance")
    else:
        try:
            result, z = forward(name, task, x)
            record.update(passed=True, **result)
            np.savez_compressed(
                path.with_suffix(".npz"), **{k: z[k] for k in ("t", "qpos", "qvel", "u", "tau", "com")}
            )
        except (ArithmeticError, ValueError) as exc:
            record.update(passed=False, reason=str(exc))
    check(key, record)
    tmp = path.with_suffix(".partial")
    pack(tmp, record)
    tmp.replace(path)
    print(
        key,
        record["original_ticks"] / 25,
        record["ticks"] / 25 if record["passed"] else record["reason"],
        flush=True,
    )


def check(key, row):
    raw = read(DATA / "shapes.json")["trajectories"][key]
    if (
        row["key"] != key
        or row["input"] != digest(raw)
        or row["original_ticks"] != cases()[key]
        or row["version"] != digest(settings())
        or type(row["passed"]) is not bool
        or row["passed"] != ("readings" in row)
        or row["passed"] == ("reason" in row)
    ):
        raise ValueError("Changed shape, clock or task")
    for part, n, p in zip(row["stages"], (len(raw["offsets_rad"]), 84), (FIRST, SECOND), strict=True):
        x = np.asarray(part["offsets_rad"])
        if (
            part["knots"] != n
            or x.shape != (n, 6)
            or not np.isfinite(x).all()
            or len(part["history"]) != p["rounds"]
        ):
            raise ValueError("Changed shape controls")
    if not row["passed"]:
        return
    check_pair(row["readings"], row["ticks"], limb=True)
    if (
        not row["stages"][-1]["corrected"]
        or len(row["clock_coefficients"]) != 126
        or not all(0 < v < np.inf for v in row["clock_coefficients"])
        or row["clearance_m"] <= 0.006
        or not all(
            abs(item["time_s"] * 25 - row["ticks"]) < 1e-7 and item["fuel_kg"] == item["peak_jet"] == 0
            for item in row["readings"]
        )
    ):
        raise ValueError("Changed clock, posture or firing")


def load():
    obj = read(PATH)
    if obj["settings"] != settings() or obj["checksum"] != digest(obj["results"]):
        raise ValueError("Changed path optimization")
    for k, r in zip(sorted(cases()), obj["results"], strict=True):
        check(k, r)
    return obj["results"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("labels", nargs="*")
    parser.add_argument("--collect", action="store_true")
    parser.add_argument("--verify", action="store_true")
    parser.add_argument(
        "--interpreted", action="store_true", help="Use CasADi evaluation without local C compilation"
    )
    args = parser.parse_args()
    if args.collect:
        rows = [read(args.folder / (k + ".json")) for k in sorted(cases())]
        for k, row in zip(sorted(cases()), rows, strict=True):
            check(k, row)
        pack(PATH, dict(settings=settings(), results=rows, checksum=digest(rows)))
    if args.collect or args.verify:
        checked = [r for r in load() if r["passed"]]
        print("accepted", len(checked), "timely", sum(r["ticks"] <= 450 for r in checked))
    else:
        args.folder.mkdir(exist_ok=True, parents=True)
        for key in args.labels or sorted(cases()):
            run(args.folder, key, native=not args.interpreted)


if __name__ == "__main__":
    main()
