"""Reproducible zero-torque tests of three example non-leg layouts."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .build import write
from .common import AUX_TOTAL_N, LEG_N, MAIN_N
from .envelope import Envelope, strongest
from .mobility import evaluate, read, sphere, table, tag
from .morphology import DIRECTORY, Prototype

STANCES = {
    "zeong": ("ready", "fold", "extend"),
    "ball": ("ready", "fold", "extend"),
    "oggo": ("ready", "diagonal", "up", "split", "diverge"),
}
SENSITIVITY = {
    "matched": {"split": AUX_TOTAL_N / (AUX_TOTAL_N + 2 * (LEG_N + MAIN_N))},
    "feed05": {"split": 0.05},
    "feed15": {"split": 0.15},
    "lighter_arms": {"arm_mass": 0.50},
    "heavier_arms": {"arm_mass": 1.50},
}


def setup(key, pose, folder):
    params = {}
    if pose in SENSITIVITY:
        params = SENSITIVITY[pose]
    if pose == "cant":
        params = dict(cant=27.0)
    if pose == "mass":
        params = dict(mass=59000.0)
    p = Prototype(key, **params).compile(folder)
    return p, p.configuration("ready" if params else pose)


def job(item):
    key, pose, delay, level = item
    with TemporaryDirectory() as temp:
        p, q = setup(key, pose, Path(temp))
        distance = p.clearance([q])
        r = p.rig()
        env = Envelope(r, q, delay)
        name = tag(key, pose, delay)
        folder = DIRECTORY / "solutions"
        row = evaluate(env, key, pose, level, folder, name=name, validate=delay == 0.5, peak_tol=0.005)
        row.update(
            clearance_m=distance,
            assumptions=p.config,
            reference=pose in STANCES[key],
            extents_m=p.extents(q).tolist(),
            aligned_ceiling_m_s2=p.thrust / p.gross,
        )
        if row["max_m_s2"] > row["aligned_ceiling_m_s2"] + 1.0e-6:
            raise AssertionError("Supply exceeded")
        write(folder / (name + ".json"), row)


def sweep():
    # Equal pitch vs differential pitch, stopped posture at each sample.
    p = Prototype("oggo").compile()
    rows = []
    for tilt in np.arange(0.0, 91.0, 5.0):
        for mode, angles in [
            ("coupled", [tilt, tilt]),
            ("opposed", [tilt, -tilt]),
            ("single", [0.0, tilt]),
        ]:
            q = p.q.copy()
            q[[0, 3]] = np.deg2rad(angles)
            e = Envelope(p.rig(), q)
            ideal = e.rig.cap[e.rig.main] @ e.nominal[e.rig.main]
            peak = strongest(e, 0.005)
            rows.append(
                dict(
                    mode=mode,
                    angle_deg=float(tilt),
                    main_only_uncorrected_m_s2=float(np.linalg.norm(ideal) * 1.0e3 / p.gross),
                    min_m_s2=e.radius(tolerance=1.0e-5)["radius_kN"] * 1.0e3 / p.gross,
                    max_m_s2=peak["lower_kN"] * 1.0e3 / p.gross,
                    forward_m_s2=e.ray(np.array([1.0, 0, 0]))[0] * 1.0e3 / p.gross,
                    up_m_s2=e.ray(np.array([0.0, 0, 1]))[0] * 1.0e3 / p.gross,
                    blocked=sum(i["limit"] < 0.0 for i in e.obstructions.values()),
                    clearance_m=p.clearance([q]),
                )
            )
    table(DIRECTORY / "drums.csv", rows)
    write(DIRECTORY / "drums.json", rows)


def run(level=5, workers=8, reuse=False):
    DIRECTORY.mkdir(exist_ok=True, parents=True)
    tasks = []
    for key, stances in STANCES.items():
        Prototype(key).compile()
        for pose in stances:
            for delay in (0.0, 0.1, 0.5):
                tasks.append((key, pose, delay, level))
        variants = ["cant"] if key == "ball" else ["mass"] if key == "oggo" else []
        for pose in [*SENSITIVITY, *variants]:
            tasks.append((key, pose, 0.5, level))
    folder = DIRECTORY / "solutions"

    def cached(item):
        name = tag(*item[:3])
        k = folder / (name + ".json")
        if not reuse or not k.is_file() or "reference" not in read(k):
            return False
        with np.load(k.with_suffix(".npz")) as f:
            return len(f["accelerations"]) == len(sphere(level)[0])

    with ProcessPoolExecutor(workers) as pool:
        list(pool.map(job, [j for j in tasks if not cached(j)]))
    rows = []
    cases = []
    spectra = {}
    dirs, faces, w = sphere(level)
    for key, pose, delay, _ in tasks:
        name = tag(key, pose, delay)
        meta = read(folder / (name + ".json"))
        cases.append(meta)
        with np.load(folder / (name + ".npz")) as f:
            spectra[name] = f["accelerations"]
        if pose in STANCES[key] and delay > 0.0:
            prev = tag(key, pose, 0.1 if delay == 0.5 else 0.0)
            if np.max(spectra[prev] - spectra[name]) > 2.0e-6:
                raise ArithmeticError("Envelope decreased on preparation")
        row = {k: v for k, v in meta.items() if isinstance(v, (str, float, int))}
        rows.append(
            {
                **row,
                **{k + "_m_s2": v["a"] for k, v in meta["tests"].items() if k not in ("weak", "peak")},
            }
        )
    np.savez_compressed(DIRECTORY / "sphere.npz", directions=dirs, faces=faces, weight=w, **spectra)
    write(
        DIRECTORY / "envelopes.json",
        dict(level=level, directions=len(w), samples=len(tasks) * len(w), cases=cases),
    )
    table(DIRECTORY / "envelopes.csv", rows)
    sweep()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--level", type=int, default=5, choices=(2, 3, 4, 5, 6))
    ap.add_argument("--reuse", action="store_true")
    run(**vars(ap.parse_args()))
