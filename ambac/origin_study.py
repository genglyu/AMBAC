"""Reproducible matrix of relaxed, closed and hybrid 16-axis transfers."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict, replace
from time import perf_counter

import mujoco as mj
import numpy as np

from .continuation import Segment, Transfer
from .experiment import save_csv
from .mission import Options, Weights
from .origin import GENERATOR, Layout, dexterous, dexterous_xml, parts, static
from .origin_controls import DEST, MIXED
from .spatial_export import orientation

SPEED = Weights(0.0, 0.0, 1.0)
BASE = Options(SPEED, "ambac", False, refine=70, multistart=True)
STD = Layout()
CASES = {
    "early": {},
    "middle": dict(layout=Layout(stage="middle")),
    "back": dict(layout=Layout(carry="back")),
    "core": dict(layout=Layout(carry="core")),
    "bare": dict(layout=Layout.bare()),
    "no_margin": dict(reserve=0.0),
    "reserve15": dict(reserve=0.15),
    "reserve20": dict(reserve=0.20),
    "bias05": dict(bias=0.05),
    "bias20": dict(bias=0.20),
    "bias50": dict(bias=0.50),
    "bias100": dict(bias=1.0),
    "closed": dict(options=replace(BASE, reset=True)),
    "twist_locked": dict(lock_twist=True),
    "bend_locked": dict(options=replace(BASE, lock_bends=True)),
    "jets": dict(options=replace(BASE, mode="jets")),
    "hybrid": dict(options=replace(BASE, mode="hybrid")),
    "hybrid_fixed": dict(options=replace(BASE, mode="hybrid", fixed_axes=True)),
    "balanced": dict(options=replace(BASE, mode="auto", weights=Weights())),
    "sprint": dict(options=replace(BASE, cap=1.0e6, rate=360.0)),
    "direct_power": dict(options=replace(BASE, cap=1.0e6, rate=360.0, power_limit=GENERATOR)),
    "yaw90": dict(goal=(90, 0, 0)),
    "pitch90": dict(goal=(0, 90, 0)),
    "roll90": dict(goal=(0, 0, 90)),
    "half": dict(goal=(180, 0, 0)),
    "half_openjet": dict(goal=(180, 0, 0), options=replace(BASE, mode="hybrid")),
    "half_jets": dict(goal=(180, 0, 0), options=replace(BASE, mode="jets")),
    "half_closed": dict(goal=(180, 0, 0), options=replace(BASE, reset=True)),
    "half_power": dict(
        goal=(180, 0, 0), options=replace(BASE, cap=1.0e8, rate=1.0e4, power_limit=GENERATOR)
    ),
}


def write_json(path, data):
    raw = (
        json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False, default=lambda v: v.item())
        + "\n"
    )
    path.parent.mkdir(exist_ok=True, parents=True)
    path.write_text(raw, encoding="utf8")


def record(task, run):
    return dict(
        plan=asdict(run.plan),
        options=asdict(task.options),
        layout=asdict(task.layout),
        reserve=task.reserve,
        gap=task.gap,
        lock_twist=task.lock_twist,
        bias=task.bias,
        stats=run.stats,
        proposals=len(task.candidates),
    )


def options_for(rec):
    o = rec["options"].copy()
    o["weights"] = Weights(**o["weights"])
    return Options(**o)


def restore(rec, *, plant=None):
    p = Segment(**rec["plan"])
    task = Transfer(
        orientation(p.goal),
        orientation(p.start),
        p.q0,
        options=options_for(rec),
        layout=Layout(**rec["layout"]),
        reserve=rec["reserve"],
        gap=rec["gap"],
        lock_twist=rec["lock_twist"],
        bias=rec["bias"],
        plant=plant,
    )
    c = task.candidate(p.keys, p.direct, p.cycles, p.duty, p.mount == "pods", p.moment)
    # Replay the archived commands and timing, independent of any re-timing.
    c.plan = p
    return task, c


def initial_state(task):
    d = mj.MjData(task.conn.m)
    d.qpos[3:7] = task.start.as_quat(scalar_first=True)
    d.qpos[7:] = task.q0
    return d


def save_trace(path, result, ticks=720):
    path.parent.mkdir(parents=True, exist_ok=True)
    d = result.data
    ix = np.rint(np.linspace(0, len(d["t"]) - 1, min(len(d["t"]), ticks + 1))).astype(int)
    keys = (
        "t",
        "qpos",
        "qvel",
        "com",
        "com_vel",
        "H",
        "H_trunk",
        "tau",
        "integral",
        "error_deg",
        "jet_force",
        "jet_position",
        "power",
        "body_pos",
        "body_quat",
        "kinetic",
        "H_error",
        "P_error",
        "energy_error",
        "speed_deg_s",
    )
    np.savez_compressed(path, **{k: d[k][ix] for k in keys}, hold=d["hold"])


def flight(name, steps=2000):
    config = CASES[name].copy()
    goal = orientation(config.pop("goal", MIXED))
    options = config.pop("options", BASE)
    task = Transfer(goal, options=options, **config)
    stream = initial_state(task)
    t = perf_counter()
    r = task.run(name, steps=steps, state=stream)
    info = record(task, r)
    write_json(DEST / "plans" / (name + ".json"), info)
    save_trace(DEST / "traces" / (name + ".npz"), r)
    s = r.stats
    return (
        f"{name:16} {s['duration_s']:7.3f} s {s['positive_work_J'] / 1.0e3:7.1f} kJ "
        f"{s['propellant_kg']:5.2f} kg  margin {s['slack_fraction']:.3f}  "
        f"{s['source']} x{s['cycles']}  fit {perf_counter() - t:.1f}s"
    )


def records():
    return {name: json.loads((DEST / "plans" / (name + ".json")).read_text()) for name in CASES}


def export():
    save_csv(DEST / "flights.csv", [r["stats"] for r in records().values()])
    meta = {}
    for name in ("early", "middle", "back", "core", "bare"):
        layout = CASES[name].get("layout", STD)
        m = dexterous(layout)
        meta[name] = dict(inputs=asdict(layout), straight=static(m), components=parts(layout))
        (DEST / "models").mkdir(exist_ok=True)
        (DEST / "models" / f"{name}.xml").write_text(dexterous_xml(layout))
    write_json(DEST / "mass.json", meta)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--only", nargs="+", choices=CASES.keys())
    parser.add_argument("--steps", type=int, default=2000)
    args = parser.parse_args()
    DEST.mkdir(exist_ok=True, parents=True)
    fails = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs = {pool.submit(flight, name, args.steps): name for name in (args.only or CASES.keys())}
        for future in as_completed(jobs):
            try:
                print(future.result(), flush=True)
            except Exception as exc:
                print(jobs[future], "FAILED", repr(exc), flush=True)
                fails.append(jobs[future])
    if fails:
        raise ValueError(f"Rejected configurations {fails}")
    if all((DEST / "plans" / (name + ".json")).is_file() for name in CASES):
        export()


if __name__ == "__main__":
    main()
