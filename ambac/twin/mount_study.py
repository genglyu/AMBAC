"""Sensitivity to selected nozzle landmarks, using only the box plant.

The non-mesh JSON contains static observations, not a calibrated thrust model.
All other nozzles, joint centres, masses, flow limits and poses stay unchanged.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from . import OUT
from .build import write
from .common import unit
from .envelope import Envelope, safe_limits
from .mobility import evaluate, read, sphere, table
from .morphology import DIRECTORY, Prototype

FOLDER = DIRECTORY / "mounts"
MARKS = OUT / "references/landmarks.json"
STUDIES = {
    "ball": ("ready", "angle", "position", "observed"),
    "zeong": ("ready", "projected"),
    "oggo": ("ready", "uniform", "observed"),
}


def make(key, mode, folder):
    if mode not in STUDIES[key] and (key, mode) != ("zeong", "raw"):
        raise ValueError("Unknown mount experiment")
    p = Prototype(key)
    pivots = {j.link: np.array(j.origin) for j in p.joints if j.parent == "hull"}
    pivots["hull"] = np.zeros(3)
    bells = read(MARKS)[key]["visual_bells"]
    replaced = []
    for jet in p.ports:
        if jet.name not in bells or mode == "ready":
            continue
        mark = bells[jet.name]
        if mark["link"] != jet.link or jet.group != "main":
            raise ArithmeticError("Unmatched observation")
        if mode != "angle":
            # Arms can be in different postures. On these three vehicles the
            # main nozzles are on the chassis or on neutral drums only.
            field = "uniform_position_m" if mode == "uniform" else "position_m"
            local = np.asarray(mark[field]) - pivots[jet.link]
            if mode == "projected":
                # The plane through the observed lips is inside the box skirt.
                # Compare XY moments at the original safe nozzle standoff.
                local[2] = jet.pos[2]
            jet.pos = local.tolist()
        if mode in ("observed", "angle"):
            jet.axis = unit(np.array(mark["axis"])).tolist()
        jet.source = "mount sensitivity / " + mode
        replaced.append(jet.name)
    if mode != "ready" and set(replaced) != set(bells):
        raise ValueError("Missing jet mapping")
    p.data["ports"] = [j.record() for j in p.ports]
    p.data["assumptions"]["mount_case"] = mode
    return p.compile(folder)


def trial(args):
    key, mode, level = args
    name = key + "_" + mode
    path = FOLDER / name
    p = make(key, mode, path)
    env = Envelope(p.rig(), p.q, 0.5)
    result = evaluate(env, key, mode, level, path, name="envelope", validate=True, peak_tol=0.005)
    result["id"] = name
    trig = {k + "_m_s2": v["a"] for k, v in result["tests"].items() if k not in ("weak", "peak")}
    summary = {k: result[k] for k in ("key", "pose", "min_m_s2", "mean_m_s2", "max_m_s2", "area_1_pct")}
    summary.update(trig)
    summary.update(
        max_plateau_error_m_s=max(t["error_m_s"] for t in result["tests"].values()),
        disabled_main=int((env.half[env.rig.main] < 0).sum()),
    )
    if summary["disabled_main"]:
        raise ArithmeticError("Unexpected main obstruction in published comparison")
    write(path / "envelope.json", result)
    return summary


def run(workers=6, level=5):
    tasks = [(key, mode, level) for key, variants in STUDIES.items() for mode in variants]
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(trial, tasks))
    with TemporaryDirectory() as tmp:
        raw = make("zeong", "raw", Path(tmp))
        limits, log = safe_limits(raw.rig(), raw.q)
        blocked = [
            j.name for j, val in zip(raw.ports, limits, strict=True) if j.group == "main" and val < 0
        ]
    d, faces, weights = sphere(level)
    values = {}
    for row in rows:
        name = row["key"] + "_" + row["pose"]
        with np.load(FOLDER / name / "envelope.npz") as data:
            values[name] = data["accelerations"]
    np.savez_compressed(FOLDER / "sphere.npz", directions=d, faces=faces, weight=weights, **values)
    table(FOLDER / "summary.csv", rows)
    write(
        FOLDER / "summary.json",
        dict(
            cases=rows,
            directions=len(d),
            level=level,
            zeong_unadjusted=dict(blocked_main=blocked, obstacles=log),
            purpose="Sensitivity only. Transfer selected observations, never infer mass from external surfaces.",
        ),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--level", type=int, choices=range(2, 7), default=5)
    run(**vars(parser.parse_args()))
