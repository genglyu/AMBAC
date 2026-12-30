"""Signed rotation-vector progress from shape motion and total angular momentum.

Account along the actual attitude path. A second, different measurement
turns off exactly one group at fixed clock and repeats the forward experiment.
"""

import argparse
import csv
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.steering import right_jacobian
from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.coupled.command import Program, Reference, forward
from ambac.twin.control.gate import digest, file_digest, series_digest
from ambac.twin.control.tracking import evaluate
from ambac.twin.design_data import ORDER
from ambac.twin.flight import flight
from scripts.conference import delegated, pathcheck, selection
from scripts.conference import direct_records as dr
from scripts.conference.atlas_data import HZ, valid_ticks
from scripts.conference.media import OUT, ROOT, pack, read

PATH = OUT / "data/turn_split.json"
CSV = OUT / "turn_split.csv"
RES = (12, 24)
NS = ("shape", "momentum")


@lru_cache(maxsize=1)
def inputs():
    parent = ROOT / "ambac"
    return {
        "schema": "ambac.rotation.progress/1",
        "sources": {
            str(f.relative_to(ROOT)): file_digest(f)
            for f in (
                Path(__file__).resolve(),
                parent / "steering.py",
                parent / "twin/control/coupled/command.py",
                selection.PATH,
                Path(delegated.__file__),
            )
        },
        "hz": HZ,
        "refined_hz": 2400,
        "coast_s": 2,
        "coordinates": "Log(R0' R) in initial body frame, differentiated with Jr",
        "mujoco": mj.__version__,
    }


@lru_cache(maxsize=1)
def design():
    src = read(selection.PATH)
    selection.table(src)
    tasks = {}
    for i in range(26):
        for k in ORDER:
            w = src["vehicles"][k][i]
            for kind in ("both", "limbs", "jets") if i == 8 else ("both",):
                if w["choices"][kind] is not None:
                    tasks[k, i, kind] = w["choices"][kind]
    return tasks


def name(slot):
    k, i, m = slot
    return f"{k}-{i:02}-{m}"


def peak(a):
    return float(np.linalg.norm(a, axis=1).max())


def separate(model, qpos, velocity, h):
    """Use both blocks of the angular momentum matrix, independently of the solver."""
    d = mj.MjData(model)
    mat = np.empty((len(qpos), 3, model.nv))
    for pos, a in zip(qpos, mat, strict=True):
        d.qpos[:] = pos
        mj.mj_kinematics(model, d)
        mj.mj_comPos(model, d)
        mj.mj_angmomMat(model, d, a, 1)
    rot = Rotation.from_quat(qpos[:, 3:7], scalar_first=True)
    locked = mat[:, :, 3:6]  # Maps body angular velocity to world angular momentum.
    inertia = rot.inv().as_matrix() @ locked
    if (
        abs(mat[:, :, :3]).max() > 1e-7
        or abs(inertia - inertia.transpose(0, 2, 1)).max() > 1e-5
        or np.linalg.eigvalsh(inertia).min() <= 0
    ):
        raise ValueError("Invalid free base or locked inertia")
    h_joints = (mat[:, :, 6:] @ velocity[:, 6:, None])[:, :, 0]
    w = np.linalg.solve(locked, np.stack([-h_joints, h], axis=2))
    r = (rot[0].inv() * rot).as_rotvec()
    if peak(r) >= np.pi - 1e-3:
        raise ValueError("Rotation log branch not supported")
    rates = np.linalg.solve(right_jacobian(r), w)
    return (
        r,
        rates,
        dict(
            angle_peak_deg=float(np.rad2deg(peak(r))),
            matrix_Nms=peak((mat @ velocity[:, :, None])[:, :, 0] - h),
            rate_rad_s=peak(w.sum(axis=2) - velocity[:, 3:6]),
        ),
    )


def account(model, z, i, ticks, res, detail=False):
    """Integrate over the full driven interval with both endpoints, excluding drift."""
    count = valid_ticks(ticks) * 4 * res + 1
    t = z["t"][:count]
    if (
        len(z["t"]) != count + 200 * res
        or not np.allclose(z["t"], np.arange(len(z["t"])) / (100 * res), atol=1e-8, rtol=0)
        or z["tau"][count - 1 :].any()
        or z["u"][count - 1 :].any()
    ):
        raise ValueError("Wrong clock or driven coast")
    r, rates, row = separate(model, z["qpos"][:count], z["qvel"][:count], z["H"][:count])
    increments = 0.5 * (rates[1:] + rates[:-1]) * np.diff(t)[:, None, None]
    total = np.rad2deg(np.cumsum(increments, axis=0))
    n = DIRECTIONS[i]
    axial = np.einsum("j,kjl->kl", n, total)
    row.update(
        samples=count,
        hz=100 * res,
        trajectory=series_digest(z),
        shape_deg=float(axial[-1, 0]),
        momentum_deg=float(axial[-1, 1]),
        integrated_deg=total[-1].T.tolist(),
        rotation_deg=np.rad2deg(r[-1]).tolist(),
        closure_deg=peak(total.sum(axis=2) - np.rad2deg(r[1:])),
        path_length_deg=float(
            np.rad2deg(np.trapezoid(np.linalg.norm(z["qvel"][:count, 3:6], axis=1), x=t))
        ),
    )
    if detail:
        row["progress_deg"] = axial[4 * res - 1 :: 4 * res].tolist()
    return row


def remove(case, key, plan, res, omit):
    """A new physical rollout. Keep the same clock, gains, starting state and remaining inputs."""
    req, ch, c = case
    off = omit == "valves"
    p = (
        replace(plan, levels=np.zeros_like(plan.levels))
        if off
        else replace(plan, ddq=np.zeros_like(plan.ddq))
    )
    mode = "limbs" if off else "jets"
    p.validate(c.rig, mode)
    motion = Reference(p, ch, req.target)
    try:
        z, s = flight(
            c.rig,
            motion,
            p.seconds,
            resolution=res,
            settle=0,
            preload=ch.x.load,
            passive=off,
            allocator=motion.allocate,
        )
    except (ArithmeticError, AssertionError) as exc:
        if str(exc) not in ("Hardware limit", "Smooth path needs contact feedback"):
            raise
        return dict(passed=False, interrupted=str(exc))
    n = int(p.ticks.sum()) * 4 * res
    if (
        not np.array_equal(z["u"][:n], np.repeat(motion.series, 4 * res, axis=0))
        or z["tau"][n:].any()
        or z["u"][n:].any()
        or len(z["t"]) != n + 200 * res + 1
        or abs(z["t"][n] - p.seconds) > 1e-8
    ):
        raise ArithmeticError("Counterfactual changed duration or the remaining valve sequence")
    error = np.rad2deg(
        (req.target.inv() * Rotation.from_quat(z["qpos"][n:, 3:7], scalar_first=True)).magnitude()
    )
    passed = False
    if s["hold_pass"] and error.max() <= 0.001 and s["path_error_m"] <= 1e-4:
        try:
            forward(key, case, mode, p, res)
        except (ArithmeticError, ValueError) as exc:
            reason = str(exc)
        else:
            reason = None
            passed = True
    else:
        reason = "Coast or COM path"
    return dict(
        passed=passed,
        reason=reason,
        error_deg=float(error.max()),
        cutoff_deg=float(error[0]),
        **{
            k: s[k]
            for k in (
                "step_s",
                "total_s",
                "path_error_m",
                "hold_speed_m_s",
                "hold_rate_deg_s",
                "hold_error_m",
                "joint_drift_deg",
                "torque_frac",
                "P_error_Ns",
                "H_error_Nms",
            )
        },
    )


def run(slot):
    key, i, mode = slot
    choice = design()[slot]
    case = dr.case(key, i)
    row = dict(label=name(slot), method=digest(inputs()), choice=choice, replays=[])
    spline = choice["source"].startswith("spline/")
    if spline:
        tag = f"{key}-{i:02}"
        pathcheck.verify(tag)
        if choice != next(selection.baseline(key, i, read(OUT / "data/atlas.json"), [])):
            raise ValueError("Different spline")
    else:
        record = delegated.direct()[choice["source"]]
        if dr.code(record)[1:] != (key, i, mode) or selection.direct(record) != choice:
            raise ValueError("Different schedule")
        p = Program.read(record["commands"])
    for idx, res in enumerate(RES):
        if spline:
            job = delegated.spline_job(tag)
            model = job[2].rig.m
            _, z = evaluate(*job, fine=bool(idx))
        else:
            model = case[2].rig.m
            m, z = forward(key, case, mode, p, res)
            prior = record["readings"][idx]
            if not all(np.isclose(prior[k], v, rtol=1e-7, atol=1e-8) for k, v in m.items()):
                raise ValueError("Different forward motion")
        a = account(model, z, i, choice["ticks"], res, detail=i == 8 and res == 24)
        if mode == "both":
            for omit in ("valves", "joints"):
                a[omit] = remove(case, key, p, res, omit)
        row["replays"].append(a)
    return check(slot, row)


def check_removed(r, ticks, hz):
    if type(r["passed"]) is not bool:
        raise ValueError("Missing intervention outcome")
    if "interrupted" in r:
        if (
            r["passed"]
            or set(r) != {"interrupted", "passed"}
            or r["interrupted"] not in ("Hardware limit", "Smooth path needs contact feedback")
        ):
            raise ValueError("No measurements on interrupted interventions")
        return
    if (
        abs(r["step_s"] * hz - 1) > 1e-8
        or abs(r["total_s"] * HZ - ticks) > 1e-6
        or not 0 <= r["cutoff_deg"] <= r["error_deg"] <= 180
        or r["passed"] != (r["reason"] is None)
        or any(not 0 <= v < np.inf for k, v in r.items() if k not in ("reason", "passed"))
        or (
            r["passed"]
            and (
                max(r["error_deg"], r["hold_rate_deg_s"], r["joint_drift_deg"]) > 0.001
                or max(r["hold_error_m"], r["path_error_m"]) > 1e-4
                or r["hold_speed_m_s"] > 1e-5
                or max(r["P_error_Ns"], r["H_error_Nms"]) > 0.002
                or r["torque_frac"] > 1.000001
            )
        )
    ):
        raise ValueError("Invalid intervention measurement")


def check(slot, row):
    _, i, mode = slot
    w = design()[slot]
    n = valid_ticks(w["ticks"])
    if row["label"] != name(slot) or row["method"] != digest(inputs()) or row["choice"] != w:
        raise ValueError("Different task")
    for a, res in zip(row["replays"], RES, strict=True):
        integrated = np.array(a["integrated_deg"])
        parts = np.array([a["shape_deg"], a["momentum_deg"]])
        finish = np.array(a["rotation_deg"])
        if (
            a["samples"] != 1 + n * 4 * res
            or a["hz"] != res * 100
            or len(a["trajectory"]) != 64
            or not 0 <= a["rate_rad_s"] < 1e-8
            or not 0 <= a["matrix_Nms"] < 1e-5
            or not 29.998 <= a["angle_peak_deg"] < 179.95
            or not 0 <= a["closure_deg"] <= 0.002
            or not 29.99 <= a["path_length_deg"] < np.inf
            or integrated.shape != (2, 3)
            or finish.shape != (3,)
            or not np.allclose(integrated @ DIRECTIONS[i], parts, atol=1e-9, rtol=0)
            or not np.linalg.norm(finish - 30 * DIRECTIONS[i]) <= 0.0011
            or not np.linalg.norm(finish - integrated.sum(0)) <= a["closure_deg"] + 1e-10
            or (mode == "limbs" and abs(parts[1]) > 1e-5)
            or (mode == "jets" and abs(parts[0]) > 1e-5)
        ):
            raise ValueError(
                "Invalid rotation accounting: "
                + name(slot)
                + " "
                + str({k: v for k, v in a.items() if k not in ("progress_deg", "valves", "joints")})
            )
        if ("progress_deg" in a) != (i == 8 and res == 24):
            raise ValueError("Unmatched trace")
        if "progress_deg" in a:
            t = np.array(a["progress_deg"])
            if t.shape != (n, 2) or not np.isfinite(t).all() or not np.array_equal(t[-1], parts):
                raise ValueError("Incorrect progress series")
        for task in ("valves", "joints"):
            if (task in a) != (mode == "both"):
                raise ValueError("Missing intervention")
            if task in a:
                check_removed(a[task], n, res * 100)
    first, last = row["replays"]
    if not np.allclose(first["integrated_deg"], last["integrated_deg"], atol=0.0005, rtol=0):
        raise ValueError("Resolution sensitivity")
    return row


def table(rows):
    result = []
    for slot, row in zip(design(), rows, strict=True):
        k, i, m = slot
        check(slot, row)
        a, b = row["replays"]
        w = design()[slot]
        x = dict(
            vehicle=k,
            axis=i,
            mode=m,
            source=w["source"],
            cutoff_s=w["ticks"] / HZ,
            shape_deg=b["shape_deg"],
            momentum_deg=b["momentum_deg"],
            path_deg=b["path_length_deg"],
            path_closure_deg=b["closure_deg"],
            impulse_Ns=w["impulse_Ns"],
        )
        for which in ("valves", "joints"):
            u, v = a.get(which), b.get(which)
            x.update(
                {
                    "no_" + which + "_pass": None if not v else int(v["passed"] and u["passed"]),
                    "no_" + which + "_coast_deg": v.get("error_deg") if v else None,
                    "no_" + which + "_rate_deg_s": v.get("hold_rate_deg_s") if v else None,
                    "no_" + which + "_result": v.get("interrupted", v.get("reason") or "passed")
                    if v
                    else None,
                }
            )
        result.append(x)
    return result


def load():
    data = read(PATH)
    if data["inputs"] != inputs() or data["checksum"] != digest(data["trials"]):
        raise ValueError("Mismatched rotation archive")
    table(data["trials"])
    return data["trials"]


def write_csv(rows, path):
    metrics = table(rows)
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(metrics[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(metrics)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--action", choices=["run", "replay", "collect", "check"], default="run")
    p.add_argument("--shard", type=int, nargs=2, default=(0, 1))
    p.add_argument("--only", nargs="+")
    a = p.parse_args()
    rank, total = a.shard
    if not 0 <= rank < total or a.action in ("collect", "check") and (total != 1 or a.only):
        p.error("Invalid partition")
    if a.only and set(a.only) - {name(s) for s in design()}:
        p.error("Unknown case")
    if a.action == "check":
        print(len(load()))
        return
    prior = load() if a.action == "replay" else None
    rows = []
    for idx, slot in enumerate(design()):
        if idx % total != rank or a.only and name(slot) not in a.only:
            continue
        file = a.folder / (name(slot) + ".json")
        if prior is not None:
            row = run(slot)
            if row != prior[idx]:
                raise ValueError("Changed turn split or counterfactual")
        else:
            if a.action == "run" and not file.exists():
                part = file.with_suffix(".partial")
                pack(part, run(slot))
                part.replace(file)
            row = check(slot, read(file))
        rows.append(row)
        b = row["replays"][-1]
        print(name(slot), *(round(b[k + "_deg"], 6) for k in NS), flush=True)
    if a.action == "collect":
        write_csv(rows, CSV)
        pack(PATH, dict(trials=rows, checksum=digest(rows), inputs=inputs()))


if __name__ == "__main__":
    main()
