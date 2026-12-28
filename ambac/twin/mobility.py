"""Full-sphere acceleration, turning performance and measured flight metrics."""

import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import mujoco as mj
import numpy as np

from . import OUT
from .boost import burn
from .build import write
from .common import D2R
from .effort import Vehicle
from .envelope import Envelope, grid, strongest
from .flight import norm
from .guard import DIRECTORY as GUARD_FOLDER
from .guard import GUARDS, balanced_pose, shoulder_trace
from .path import ready
from .payload import FOLDER as PAYLOAD
from .payload import Q0, Load, articulated_elbow, load_frames

FOLDER = OUT / "mobility"
PROFILES = ("ready", "omni", "steered")
LOADS = ("loaded", "separating", "retained", "bare", *GUARDS)
DELAYS = (0.0, 0.10, 0.50)
LAYOUTS = ("rx78", "zaku", "kit")


def read(path):
    return json.loads(path.read_text())


def table(file, rows, keys=None):
    with file.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys or list(rows[0]), extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


@lru_cache(maxsize=4)
def shield_after(t):
    case = read(PAYLOAD / "study.json")["cases"]["balanced"]
    with np.load(PAYLOAD / "balanced.npz") as z:
        i = round(t / case["step_s"])
        subset = {k: z[k][i : i + 1] for k in ("qpos", "shield")}
    p, R, size = load_frames(subset, Load())["shield"]
    return p[0], R[0], size


def instance(key, stance):
    model = None
    debris = None
    if stance in GUARDS:
        if key != "rx78":
            raise ValueError("Guard postures belong to RX")
        model = mj.MjModel.from_xml_path(str(GUARD_FOLDER / "loaded.xml"))
        rig = Vehicle("rx78", model=model, table=articulated_elbow())
        return rig, balanced_pose(rig, stance), None
    if stance in LOADS:
        if key != "rx78":
            raise ValueError("Payload belongs to the RX study")
        q = Q0
        if stance != "bare":
            name = "loaded" if stance == "loaded" else "retained"
            model = mj.MjModel.from_xml_path(str(PAYLOAD / (name + ".xml")))
        if stance == "separating":
            debris = shield_after(read(PAYLOAD / "study.json")["cases"]["balanced"]["cut_s"])
    elif stance == "ready":
        q = ready()
    elif stance == "omni":
        q = D2R * np.array(read(OUT / "authority.json")["search"]["pose_deg"])
    elif stance == "steered":
        q = D2R * np.array(read(FOLDER / "stance.json")["pose_deg"])
    else:
        raise ValueError(stance)
    v = Vehicle("zaku" if key == "kit" else key, "kit" if key == "kit" else "native", model=model)
    return v, q, debris


def create(key, stance, delay):
    rig, q, debris = instance(key, stance)
    return Envelope(rig, q, delay, debris=debris)


@lru_cache(maxsize=4)
def sphere(level):
    return grid(level)


def statistics(values, w):
    order = values.argsort()
    quantile = np.interp([0.1, 0.5, 0.9], np.cumsum(w[order]), values[order])
    return dict(
        mean_m_s2=w @ values,
        median_m_s2=quantile[1],
        p10_m_s2=quantile[0],
        p90_m_s2=quantile[2],
        area_025_pct=100.0 * w @ (values >= 0.25),
        area_05_pct=100.0 * w @ (values >= 0.5),
        area_1_pct=100.0 * w @ (values >= 1.0),
        area_2_pct=100.0 * w @ (values >= 2.0),
    )


def tag(key, pose, delay):
    return f"{key}_{pose}_{round(delay * 1000)}"


def sample(job):
    key, pose, delay, level = job
    name = tag(key, pose, delay)
    e = create(key, pose, delay)
    return evaluate(
        e,
        key,
        pose,
        level,
        FOLDER / "solutions",
        name=name,
        validate=delay == 0.5 and pose != "separating",
    )


def evaluate(e, key, pose, level, archive, *, name, validate=False, peak_tol=0.0005):
    r = e.rig
    delay = e.delay
    directions, _, w = sphere(level)
    factor = 1000.0 / r.mass
    weak = e.radius(tolerance=1.0e-5)
    peak = strongest(e, tolerance=peak_tol)
    outer = peak["upper_kN"] * factor
    inner = weak["radius_kN"] * factor
    values = np.empty(len(w))
    z = np.empty((len(w), e.N))
    for i, n in enumerate(directions):
        values[i], z[i] = e.ray(n)
    checks = e.check(directions, values, z)
    accelerations = values * factor
    if accelerations.min() < inner - 1.0e-6 or accelerations.max() > outer + 1.0e-6:
        raise AssertionError("Radius bounds violated")
    y = statistics(accelerations, w)
    d, _, low = sphere(level - 1)
    if not np.array_equal(directions[: len(d)], d):
        raise AssertionError("Refinement order")
    coarse = statistics(accelerations[: len(d)], low)
    tests = {}
    for label, n in zip(
        ("forward", "left", "up", "back", "right", "down", "weak", "peak"),
        np.vstack([np.eye(3), -np.eye(3), weak["weak_normal"], peak["direction"]]),
        strict=True,
    ):
        f, cmd = e.ray(n)
        row = dict(axis=n.tolist(), a=f * factor, jet_vectors_kN=e.unpack(cmd).tolist())
        if validate:
            # Compare an independent MuJoCo second of thrust at the settled axes.
            u = e.command(cmd)
            measured = burn(r, e.q, u, n)
            error = norm(np.asarray(measured["velocity_m_s"]) - row["a"] * n)
            if max(error, measured["angle_deg"], measured["rate_deg_s"]) > 1.0e-5:
                raise ArithmeticError(f"Plateau velocity test {name}: {error}")
            row.update(measured=measured, error_m_s=error)
        tests[label] = row
    info = dict(
        id=name,
        key=key,
        pose=pose,
        delay_s=delay,
        mass_kg=float(r.mass),
        q_deg=(e.q / D2R).tolist(),
        min_m_s2=inner,
        max_m_s2=peak["lower_kN"] * factor,
        ratio=peak["lower_kN"] * factor / inner,
        weak=weak,
        peak=peak,
        **y,
        coarse=coarse,
        checks=checks,
        tests=tests,
        restrictions=e.obstructions,
        limits_deg=e.half.tolist(),
    )
    print(
        name,
        len(directions),
        "min/mean/max",
        round(inner, 4),
        round(y["mean_m_s2"], 4),
        round(outer, 4),
        "mean change",
        round(100 * (1.0 - coarse["mean_m_s2"] / y["mean_m_s2"]), 4),
        e.obstructions,
        flush=True,
    )
    # Store compact per-direction certificates for independent reconstruction.
    archive.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        archive / (name + ".npz"),
        commands_kN=z,
        locked=e.locked,
        moving=e.ids,
        accelerations=accelerations,
    )
    write(archive / (name + ".json"), info)
    return info


def shoulder():
    """The shoulder port's neutral plume is tested against the moving free box."""
    tests = {}
    for name, meta in read(PAYLOAD / "study.json")["cases"].items():
        with np.load(PAYLOAD / (name + ".npz")) as z:
            tests[name] = shoulder_trace(z, meta)
    if (GUARD_FOLDER / "summary.json").exists():
        for name, case in read(GUARD_FOLDER / "summary.json")["cases"].items():
            tests[name] = case["shoulder"]
    write(FOLDER / "shoulder.json", tests)
    return tests


def survey(level=5, workers=10, reuse=False):
    FOLDER.mkdir(parents=True, exist_ok=True)
    jobs = [
        (key, p, delay, level)
        for key in LAYOUTS
        for p in (PROFILES + LOADS if key == "rx78" else PROFILES)
        for delay in DELAYS
    ]
    archive = FOLDER / "solutions"

    def cached(job):
        name = tag(*job[:3])
        z = archive / (name + ".npz")
        if not reuse or not (archive / (name + ".json")).is_file() or not z.is_file():
            return False
        with np.load(z) as f:
            return len(f["accelerations"]) == len(sphere(level)[0])

    with ProcessPoolExecutor(workers) as pool:
        list(pool.map(sample, [j for j in jobs if not cached(j)]))
    cases = [read(archive / (tag(*j[:3]) + ".json")) for j in jobs]
    dirs, faces, w = sphere(level)
    summary = dict(level=level, directions=len(w), samples=len(jobs) * len(w), cases=cases)
    write(FOLDER / "envelopes.json", summary)
    rows = []
    spectra = {}
    for entry in cases:
        with np.load(archive / (entry["id"] + ".npz")) as f:
            spectra[entry["id"]] = f["accelerations"]
        d = {k: v for k, v in entry.items() if isinstance(v, (str, float, int))}
        rows.append(
            {
                **d,
                **{k + "_m_s2": v["a"] for k, v in entry["tests"].items() if k not in ("weak", "peak")},
            }
        )
    for key, pose, delay, _ in jobs:
        if delay > 0:
            for short in DELAYS:
                if (
                    short < delay
                    and (spectra[tag(key, pose, short)] - spectra[tag(key, pose, delay)]).max() > 2.0e-6
                ):
                    raise AssertionError(f"More preparation time reduced the envelope of {key} {pose}")
    np.savez_compressed(FOLDER / "sphere.npz", directions=dirs, faces=faces, weight=w, **spectra)
    table(FOLDER / "envelopes.csv", rows)
    shoulder()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--level", type=int, default=5, choices=(2, 3, 4, 5, 6))
    ap.add_argument("--reuse", action="store_true")
    args = ap.parse_args()
    survey(args.level, args.workers, args.reuse)
