"""Three-dimensional trim envelopes for the armored free-flyer's RCS.

Hull planes support continuous arbitrary-direction inspection in the offline
viewer. Each hull is also tested independently against direct six-row LPs.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull

from .boost import get
from .directions import axes
from .experiment import save_csv
from .origin_study import write_json
from .soles import HOME
from .spatial import Connection
from .stance import Neutral, copy_elbow, symmetric
from .verniers import BASIS, OUT, Rig, Supply, xml

STANCES = (
    "home",
    "bend",
    "clear",
    "rapid",
    "standby",
    "side",
    "sphere",
    "moment",
    "mixed",
    "tuck",
    "full90",
)
MOUNT = ("arm", "off", "collar", "no_left", "no_right")
GUARD = 0.01


@lru_cache(maxsize=6)
def library(name):
    return json.loads((OUT / "search" / (name + ".json")).read_text())


def wish(name):
    if name == "home":
        return HOME.copy()
    if name in ("clear", "rapid", "standby"):
        return np.array(library("wide")[name][0]["wish"])
    if name in ("sphere", "side", "moment"):
        return np.array(library("final")[name][0]["wish"])
    if name == "mixed":
        return np.array(library("refined")[name][0]["wish"])
    if name == "tuck":
        return symmetric([-25, 20, 0, 96, -50, 20, 0, 90, 0, -40])
    raise ValueError("该姿势仅作静态对照。")


def stance(rig, name):
    """The isolated-elbow control and full-thrust trim are prepositioned only."""
    if name == "home":
        return HOME.copy(), None
    if name == "bend":
        return copy_elbow(64.0), None
    if name == "full90":
        return get(name)[0], None
    if name == "guard":
        request = copy_elbow(65.0)
    else:
        request = wish(name)
    prep = Neutral(Connection(rig.m), request).exact()
    return prep.end, prep


def make(key, **options):
    if key not in (*MOUNT, "extra", "left", "right"):
        raise ValueError("未知的肩部喷口配置")
    working = {"no_left": "right", "no_right": "left"}.get(key, key)
    return Rig(collar=key == "collar", **options), Supply(
        0.0 if key == "off" else 1.0,
        6.0 if key == "extra" else 4.0,
        working if working in ("left", "right") else "both",
    )


def surface(lp, torque=False):
    """Grow a 3D projection until every non-duplicate facet is supported."""
    V, E = (lp.W[3:], lp.W[:3]) if torque else (lp.W[:3], lp.W[3:])
    points = [np.zeros(3)]

    def support(n):
        opt = linprog(
            -n @ V,
            lp.A,
            lp.b,
            E,
            np.zeros(3),
            options={"dual_feasibility_tolerance": 1.0e-9, "primal_feasibility_tolerance": 1.0e-9},
        )
        if not opt.success:
            raise ArithmeticError(opt.message)
        return V @ opt.x

    points.extend(support(n) for n in BASIS)
    done = set()
    for _ in range(40):
        P = np.array(points)
        if np.linalg.matrix_rank(P) < 3:
            raise ValueError("Lower-dimensional trim surface")
        body = ConvexHull(P)
        more = []
        for face in body.equations:
            key = tuple(face.round(10))
            if key in done:
                continue
            done.add(key)
            x = support(face[:3])
            if face[:3] @ x + face[3] > 1.0e-8:
                more.append(x)
        if not more:
            break
        points.extend(more)
    else:
        raise ArithmeticError("Trim surface did not converge")
    faces = np.unique(body.equations.round(11), axis=0)
    return faces


def radial(planes, dirs):
    proj = np.asarray(dirs) @ planes[:, :3].T
    out = np.full_like(proj, np.inf, dtype=float)
    np.divide(np.maximum(0.0, -planes[:, 3]), proj, where=proj > 1.0e-9, out=out)
    return np.min(out, axis=-1)


def check_ball(lp, ball, torque):
    """Independent witness check using primal commands and the limiting dual."""
    V, E = (lp.W[3:], lp.W[:3]) if torque else (lp.W[:3], lp.W[3:])
    loads = np.array(ball["allocations"])
    X = loads[:, lp.ids]
    if (
        np.any(loads < -2.0e-8)
        or np.max(lp.A @ X.T - lp.b[:, None]) > 2.0e-7
        or np.max(abs(E @ X.T)) > 2.0e-7
        or np.any(loads[:, ~lp.geom.clear] > 1.0e-9)
    ):
        raise AssertionError("Ball witness infeasible")
    val = V @ X.T
    if np.linalg.matrix_rank(val) > 2:
        inner = -ConvexHull(val.T).equations[:, 3].max()
        if inner < ball["lower"] - 2.0e-7:
            raise AssertionError("Bad radial lower bound")
    elif ball["lower"] > 1.0e-7:
        raise AssertionError("Bad degenerate lower bound")
    n = np.array(ball["direction"])
    dual = np.array(ball["dual"])
    y = dual[:-3]
    if (
        abs(np.linalg.norm(n) - 1) > 1.0e-7
        or min(y) < -1.0e-8
        or (y @ lp.A + dual[-3:] @ E - n @ V).min() < -1.0e-7
        or abs(y @ lp.b - ball["upper"]) > 2.0e-7
    ):
        raise AssertionError("Bad radial upper bound")


def metrics(rig, q, geom, supply, trace=False):
    lp = geom.allocator(supply)
    f = lp.ball(trace=trace)
    m = lp.ball(True, trace=trace)
    if trace:
        check_ball(lp, f, False)
        check_ball(lp, m, True)
    l = [lp.radial(n)[0] for n in BASIS]
    torque = [lp.radial(n, True)[0] for n in BASIS]
    return dict(
        rF=f["lower"],
        rM=m["lower"],
        left=l[2],
        right=l[3],
        force=l,
        torque=torque,
        both=min(l[2:4]),
        clear=geom.clear.tolist(),
        available=len(lp.ids),
        com=geom.center.tolist(),
        gap=rig.gap(q),
        reserve=rig.reserve(q),
        force_ball=f,
        moment_ball=m,
    )


def profile(job):
    name, key = job
    rig, supply = make(key)
    q, prep = stance(rig, name)
    g = rig.geometry(q, extra=GUARD)
    stats = metrics(rig, q, g, supply, True)
    lp = g.allocator(supply)
    planes = [surface(lp, t) for t in (False, True)]
    directions = list(axes())
    normals = np.stack([x[2] for x in directions])
    # Additional non-grid directions, independent of the support search.
    random = np.random.default_rng(278).normal(size=(28, 3))
    random /= np.linalg.norm(random, axis=1)[:, None]
    samples = []
    for t in range(2):
        probe = np.vstack(
            [normals, random, BASIS, stats["force_ball" if t == 0 else "moment_ball"]["direction"]]
        )
        y = radial(planes[t], probe)
        direct = np.array([lp.radial(n, t)[0] for n in probe])
        err = np.max(abs(direct - y))
        if (
            err > 1.0e-5
            or abs(stats["rF" if t == 0 else "rM"] - max(0.0, -planes[t][:, 3].max())) > 1.0e-6
        ):
            raise AssertionError(f"{name} {key} surface inconsistency {err} {y.min()} {direct.min()}")
        samples.append(direct[: len(normals)])
        stats["error_" + str(t)] = float(err)
    readings = [
        dict(
            stance=name,
            mount=key,
            az=az,
            el=el,
            fx=n[0],
            fy=n[1],
            fz=n[2],
            force_kN=samples[0][i],
            torque_kNm=samples[1][i],
        )
        for i, (az, el, n) in enumerate(directions)
    ]
    stats.update(
        stance=name,
        mount=key,
        angles_deg=np.rad2deg(q).tolist(),
        q=q.tolist(),
        prep=prep.timing() if prep else None,
        force_planes=planes[0].tolist(),
        moment_planes=planes[1].tolist(),
    )
    output = OUT / "maps" / f"{name}_{key}.json"
    write_json(output, stats)
    print(f"{name:9} {key:7} {stats['rF']:.3f} kN / {stats['rM']:.3f} kN m", flush=True)
    return readings


def scalar_stats(label, stats):
    return dict(
        **label,
        r_force_kN=stats["rF"],
        r_torque_kNm=stats["rM"],
        left_kN=stats["left"],
        right_kN=stats["right"],
        valves=stats["available"],
        left_clear=stats["clear"][-2],
        right_clear=stats["clear"][-1],
        reserve=stats["reserve"],
        gap_m=stats["gap"],
        **{k: v for k, v in zip(["xp", "xm", "yp", "ym", "zp", "zm"], stats["force"], strict=True)},
    )


def margin(name):
    rig, supply = make("arm")
    q, _ = stance(rig, name)
    rows = []
    for angle in (3.0, 5.0, 6.0, 7.0, 9.0):
        for buffer in (0.01, 0.025):
            geom = rig.geometry(q, degrees=angle, extra=buffer)
            stats = metrics(rig, q, geom, supply)
            rows.append(scalar_stats(dict(stance=name, half_deg=angle, buffer_m=buffer), stats))
    return rows


def supply_study(name):
    rig, _ = make("arm")
    q, _ = stance(rig, name)
    rows = []
    g = rig.geometry(q, extra=GUARD)
    for power in (0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 4.0):
        for budget in [4.0] if not power else [4.0, 4.0 + power * 2]:
            stats = metrics(rig, q, g, Supply(power, budget))
            rows.append(scalar_stats(dict(stance=name, shoulder_kN=power, total_kN=budget), stats))
    return rows


def elbow(pair):
    key, deg = pair
    rig, supply = make(key)
    q = copy_elbow(deg)
    g = rig.geometry(q, extra=GUARD)
    row = metrics(rig, q, g, supply)
    return scalar_stats(dict(mount=key, elbow_deg=deg), row)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=10)
    args = p.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "arm.xml").write_text(xml())
    (OUT / "collar.xml").write_text(xml(collar=True))
    jobs = [(s, m) for s in STANCES for m in MOUNT]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        items = list(pool.map(profile, jobs))
        save_csv(OUT / "axes.csv", sum(items, []))
        save_csv(OUT / "cones.csv", sum(pool.map(margin, STANCES), []))
        save_csv(OUT / "supply.csv", sum(pool.map(supply_study, STANCES), []))
        save_csv(
            OUT / "elbow.csv", list(pool.map(elbow, [(k, a) for k in MOUNT for a in range(24, 121, 2)]))
        )
    main_rows = []
    for name, key in jobs:
        data = read_map(name, key)
        prep = data["prep"] or {}
        main_rows.append(
            scalar_stats(
                dict(
                    stance=name,
                    mount=key,
                    prep_s=prep.get("seconds", 0.0),
                    work_kJ=prep.get("work_kJ", 0.0),
                    prepositioned_only=name in ("bend", "full90"),
                ),
                data,
            )
        )
    save_csv(OUT / "stances.csv", main_rows)


@lru_cache(maxsize=64)
def read_map(name, mount="arm"):
    if name not in STANCES or mount not in MOUNT:
        raise ValueError("Unknown posture or mount")
    return json.loads((OUT / "maps" / f"{name}_{mount}.json").read_text())


if __name__ == "__main__":
    main()
