"""Independently rebuild all design-scale plants and their acceleration fields."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import copy
from functools import lru_cache
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .angular import acceleration
from .build import write
from .common import D2R
from .design import FOLDER, NAMES, Design
from .design_data import DATA, ORDER
from .envelope import Envelope, safe_limits
from .mobility import evaluate, sphere, table
from .morph_loop import SEEDS, solve
from .morph_turn import trial
from .slew import CAP, Inverse, timing

TURNS = FOLDER / "turns"


def dimensions():
    """World-aligned reference copies of the five plants and the extended pod.

    The numeric URDF uses local origins. For measurement and plotting expose
    joint centers and force vectors in a single frame for each posture as well.
    """
    sizes, features = [], []
    for name in (*ORDER, "oggo_deployed"):
        p, q, inv, _ = configure(name, 1.0)
        meta = p.meta
        deployed = name == "oggo_deployed"
        for pose, val in (("datum", q * 0.0), ("ready", q)):
            r = inv.rig
            state = r.at(val)
            d, m = r.d, r.m
            reach = (np.abs(d.geom_xmat.reshape(-1, 3, 3)) @ m.geom_size[..., None])[..., 0]
            lower = (d.geom_xpos - reach).min(axis=0)
            size = (d.geom_xpos + reach).max(axis=0) - lower
            sizes.append(
                dict(
                    key=name,
                    title=meta["title"],
                    version=meta["version"],
                    pose=pose,
                    dimension=meta["datum"],
                    published_length_m=meta.get("length_m"),
                    published_width_m=meta.get("width_m"),
                    published_height_m=meta["height_m"],
                    model_x_m=size[0],
                    model_y_m=size[1],
                    model_z_m=size[2],
                    bottom_z_m=lower[2],
                    com_x_m=state.c[0],
                    com_y_m=state.c[1],
                    com_z_m=state.c[2],
                    joint_count=len(q),
                    nozzle_count=len(r.names),
                    gross_kg=p.gross,
                    mass_kind=meta["mass_kind"],
                    thrust_kgf=meta["thrust_kgf"],
                    thrust_kind=meta["thrust_kind"],
                    dimension_source=meta["height_source"],
                    drawing=meta["drawing"],
                    estimate=meta["estimate"],
                    note=meta["note"],
                    alignment="展臂估算"
                    if deployed
                    else "准备姿势"
                    if pose == "ready"
                    else meta["datum"],
                )
            )

            def record(
                kind,
                tag,
                link,
                group,
                point,
                axis,
                angle=None,
                limit=None,
                *,
                name=name,
                pose=pose,
                lower=lower,
            ):
                features.append(
                    dict(
                        key=name,
                        pose=pose,
                        kind=kind,
                        name=tag,
                        link=link,
                        group=group,
                        x_m=point[0],
                        y_m=point[1],
                        z_m=point[2],
                        above_bottom_m=point[2] - lower[2],
                        axis_x=axis[0],
                        axis_y=axis[1],
                        axis_z=axis[2],
                        angle_deg=angle,
                        limit_N=limit,
                    )
                )

            for j, entry in enumerate(p.data["joints"]):
                idx = m.joint(entry["name"]).id
                record(
                    "joint", entry["name"], entry["link"], "", d.xanchor[idx], d.xaxis[idx], val[j] / D2R
                )
            for j, entry in enumerate(p.data["ports"]):
                if r.names[j] != entry["name"]:
                    raise ValueError("Port order mismatch")
                record(
                    "force",
                    entry["name"],
                    entry["link"],
                    entry["group"],
                    state.r[j],
                    state.n[j],
                    limit=entry["limit"],
                )
    table(FOLDER / "dimensions.csv", sizes)
    table(FOLDER / "coordinates.csv", features)


def field(job):
    key, mode, level = job
    p = Design(key, mode).compile()
    env = Envelope(p.rig(), p.q, 0.5)
    gap = p.clearance([p.q])
    name = key + "_" + mode
    if (env.half[env.rig.main | env.rig.leg] < 0).any():
        raise ArithmeticError("Blocked main or leg outlet")
    row = evaluate(env, key, mode, level, p.base, name="envelope", validate=True, peak_tol=0.005)
    r = env.rig
    r.at(p.q)
    # Eliminate translation, retaining the about-COM inertia in the body frame.
    M = r.M[:6, :6]
    I = M[3:, 3:] - M[3:, :3] @ np.linalg.solve(M[:3, :3], M[:3, 3:])
    geom = dict(
        clearance_m=gap,
        datum_extent_m=p.extents(p.q * 0).tolist(),
        ready_extent_m=p.extents(p.q).tolist(),
        com_m=r.at(p.q).c.tolist(),
        locked_inertia_kg_m2=I.tolist(),
        principal_kg_m2=np.linalg.eigvalsh(I).tolist(),
    )
    row.update(id=name, geometry=geom, angular=[acceleration(p, p.q, i, True) for i in range(3)])
    write(p.base / "envelope.json", row)
    result = dict(
        key=key,
        pose=mode,
        ndof=p.model.nu,
        mass_kg=p.gross,
        thrust_N=p.thrust,
        feed_fraction=p.split,
        ceiling_m_s2=p.thrust / p.gross,
        disabled_rcs=int((env.half[env.rig.aux] < 0).sum()),
        clearance_m=gap,
        **{k: row[k] for k in ("min_m_s2", "mean_m_s2", "max_m_s2", "area_1_pct")},
        **{k + "_m_s2": v["a"] for k, v in row["tests"].items() if k not in ("weak", "peak")},
        **{
            k + "_deg_s2": v["angular_deg_s2"]
            for k, v in zip(("roll", "pitch", "yaw"), row["angular"], strict=True)
        },
        max_plateau_error_m_s=max(v["error_m_s"] for v in row["tests"].values()),
    )
    if result["max_m_s2"] > result["ceiling_m_s2"] + 1e-6:
        raise ArithmeticError("Total thrust exceeded")
    return result


@lru_cache(maxsize=8)
def configure(name, gain):
    key = "oggo" if name == "oggo_deployed" else name
    mode = "deployed" if name == "oggo_deployed" else "nominal"
    if gain != 1.0:
        raise ValueError("Profile torque study uses the stated actuator table")
    with TemporaryDirectory() as tmp:
        p = Design(key, mode).compile(Path(tmp))
    plant = p.rig()
    half, _ = safe_limits(plant, p.q, 0.0)
    blocked = [plant.names[i] for i in np.flatnonzero(half < 0.0)]
    rcs = p.rig(variant="rcs", blocked=blocked)
    cap = CAP if len(p.q) == 20 else np.full(len(p.q), 75 * D2R)
    return p, p.q, Inverse(plant, learned=False, q0=p.q, cap=cap), rcs


def recover(p, inv, vector):
    """Try bounded direct reach, closed loops and loops with nonzero endpoints.

    All candidates start from the same actual posture. The selected path must
    still pass the complete MuJoCo verification including the release window.
    """
    candidates = []

    def record(keys, pos, path, seed):
        gap = p.clearance(pos)
        duration = timing(inv.rig, inv.conn, keys, p.q)
        travel = float(np.linalg.norm(np.diff(pos, axis=0), axis=1).sum())
        candidates.append((duration, travel, keys, dict(path=path, seed=seed, probe_clearance_m=gap)))

    if p.name == "oggo" and p.mode == "nominal":
        # Folding places the hand below the hull. Bound upward travel of
        # the drum and forearm, then recheck the actual swept geometry.
        limited = copy(inv)
        limited.hi = inv.hi.copy()
        limited.lo = inv.lo.copy()
        limited.hi[[0, 3]] = D2R * 1.4
        limited.lo[[2, 5]] = D2R * -0.2
        try:
            x = limited.optimize(vector, n=14)[0]
            x = limited.correct(vector, x, n=90)[0]
            record(np.array([x]), p.q + np.linspace(0, 1, 301)[:, None] * x, "bounded", -1)
        except ArithmeticError:
            pass
    for finish in (True, False):
        for seed in range(len(SEEDS)):
            try:
                keys, pos = solve(inv, vector, seed, finish)
                record(keys, pos, "loop_tail" if finish else "closed", seed)
            except ArithmeticError:
                continue
    if not candidates:
        raise ArithmeticError("No clear path from this starting pose")
    _, _, keys, info = min(candidates, key=lambda c: c[:2])
    info["candidates"] = len(candidates)
    return keys, info


def turn(job):
    name, control, i, res = job
    try:
        return trial(
            (name, control, i, 1.0, 1.0, res), configure=configure, archive=TURNS, recover=recover
        )
    except ArithmeticError as ex:
        # Geometrically invalid or unreachable single strokes count as failures.
        # Do not silently drop a direction from the denominator.
        return dict(
            key=name, mode=control, index=i, resolution=res, angle_deg=1.0, passed=False, failure=str(ex)
        )


def run(workers=8, level=5, only="all"):
    FOLDER.mkdir(exist_ok=True, parents=True)
    write(FOLDER / "catalog.json", DATA)
    dimensions()
    with ProcessPoolExecutor(workers) as pool:
        if only != "turns":
            tasks = [(k, variant, level) for k in ORDER for variant in NAMES[k]]
            rows = list(pool.map(field, tasks))
            dirs, faces, w = sphere(level)
            spectra = {}
            for key, mode, _ in tasks:
                path = Design(key, mode).base
                with np.load(path / "envelope.npz") as f:
                    spectra[key + "_" + mode] = f["accelerations"]
            np.savez_compressed(FOLDER / "sphere.npz", directions=dirs, faces=faces, weight=w, **spectra)
            table(FOLDER / "fields.csv", rows)
            write(FOLDER / "fields.json", dict(cases=rows, directions=len(dirs), level=level))
        if only != "fields":
            TURNS.mkdir(exist_ok=True, parents=True)
            keys = (*ORDER, "oggo_deployed")
            jobs = [(k, m, i, 6) for k in keys for m in ("ambac", "rcs") for i in range(26)]
            jobs += [(k, m, 8, 12) for k in keys for m in ("ambac", "rcs")]
            raw = list(pool.map(turn, jobs))
            write(TURNS / "rows.json", raw)
            table(TURNS / "rows.csv", raw, keys=list(dict.fromkeys(k for r in raw for k in r)))
            summary = {}
            for name in keys:
                summary[name] = {}
                for strategy in ("ambac", "rcs"):
                    allrows = [r for r in raw if r["key"] == name and r["mode"] == strategy]
                    good = [r for r in allrows if r["resolution"] == 6 and r["passed"]]
                    failed = [r["index"] for r in allrows if r["resolution"] == 6 and not r["passed"]]
                    half = next(r for r in allrows if r["resolution"] == 12)
                    example = next((r for r in good if r["index"] == 8), None)
                    metrics = {}
                    if good:
                        metrics = dict(
                            median_time_s=float(np.median([r["total_s"] for r in good])),
                            median_work_kJ=float(np.median([r["work_kJ"] for r in good])),
                            median_fuel_kg=float(np.median([r["fuel_kg"] for r in good])),
                            min_reserve=min(r["reserve"] for r in good),
                            max_hold_error_deg=max(r["hold_error_deg"] for r in good),
                            max_hold_rate_deg_s=max(r["hold_rate_deg_s"] for r in good),
                        )
                    refine = None
                    if example and half["passed"]:
                        refine = {
                            k: abs(half[k] - example[k])
                            for k in ("total_s", "fuel_kg", "work_kJ", "hold_error_deg")
                        }
                    paths = {
                        path: sum(r["path"] == path for r in good)
                        for path in ("direct", "bounded", "closed", "loop_tail", "locked")
                    }
                    summary[name][strategy] = dict(
                        passed=len(good),
                        failed=failed,
                        attempted=26,
                        paths=paths,
                        example=example,
                        refinement=refine,
                        **metrics,
                    )
                    print(name, strategy, len(good), failed, flush=True)
            write(TURNS / "summary.json", summary)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--level", type=int, default=5, choices=range(2, 7))
    ap.add_argument("--only", choices=("all", "turns", "fields"), default="all")
    run(**vars(ap.parse_args()))
