"""Independent checks of the final plans, safety margins and model mismatch."""

import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from .experiment import save_csv
from .flight import fly
from .guidance import correct, repair_clearance
from .simulate import clearance
from .spatial import _PULSE, Arc, Connection, Maneuver, basis, model, rotation
from .spatial_export import DEST


def get_records():
    return {r["plan"]["name"]: r for r in json.loads((DEST / "plans.json").read_text())}


def from_record(r):
    return Maneuver(**r["plan"])


def resolution(job):
    record, steps = job
    p = from_record(record)
    r = fly(
        p,
        record["options"]["cap"],
        record["options"]["rate"],
        steps,
        fixed_axes=record["options"].get("fixed_axes", False),
    )
    keys = [
        "name",
        "dt_s",
        "attitude_error_deg",
        "hold_error_deg",
        "final_omega_deg_s",
        "max_com_drift_m",
        "H_error_Nms",
        "energy_error_J",
        "propellant_kg",
        "positive_work_J",
        "peak_torque_Nm",
        "peak_jet_N",
    ]
    return dict(steps=steps, **{k: r.stats[k] for k in keys})


def motion_bound(m, keys):
    """Upper bound on speed of a point of a shell, relative to the trunk.

    Work in normalized time, where all steps of a repeated motion are equal.
    Bound the distance to each ancestor hinge by summing chain lengths.
    """
    k = np.asarray(keys).reshape(3, 12)
    # Quintic step acceleration peaks below 6. B-spline derivatives stay
    # inside the convex hull of their control points on the clamped domain.
    peak_acc = np.max(np.abs(_PULSE.derivative(2).c)) * (np.abs(k[0]) + np.abs(k[1])) + 6 * np.abs(k[2])
    samples = 500
    v = np.abs(basis(np.linspace(0.0, 1.0, samples + 1))[1] @ k).max(axis=0) + peak_acc / (2 * samples)
    speed = 0.0
    for g in range(m.ngeom):
        body = m.geom_bodyid[g]
        radius = np.linalg.norm(m.geom_pos[g]) + m.geom_rbound[g]
        bound = 0.0
        while body > 1:
            begin = m.body_jntadr[body] - 1
            bound += radius * v[begin : begin + m.body_jntnum[body]].sum()
            radius += np.linalg.norm(m.body_pos[body])
            body = m.body_parentid[body]
        speed = max(speed, bound)
    return speed


def dense_clearance(record):
    p = from_record(record)
    q = np.load(DEST / "traces" / f"{p.name}.npz")["qpos"]
    m = model()
    # Check every saved state. No display meshes enter this calculation.
    near = clearance(m, q, p.cycles, samples=len(q))
    if near <= 0:
        raise AssertionError(f"interference {p.name} {near}")
    speed = motion_bound(m, p.keys)
    # Any instant is within half a sample of a checked pose. Two moving
    # shells can approach at most twice the largest point speed. This is
    # a numerical check for the commanded path, not a hardware guarantee.
    n = max(40, int(np.ceil(1.5 * speed / near)))
    for _ in range(4):
        poses = np.broadcast_to(m.qpos0, (n + 1, m.nq)).copy()
        poses[:, 7:] = basis(np.linspace(0.0, 1.0, n + 1))[0] @ np.asarray(p.keys).reshape(3, 12)
        closest = clearance(m, poses, 1)
        if closest > speed / n:
            break
        n *= 2
    else:
        raise AssertionError(f"Could not resolve intersample clearance for {p.name}")
    return dict(
        name=p.name,
        points=len(q),
        sparse_m=clearance(m, q, p.cycles, samples=p.cycles * 320 + 1),
        full_m=near,
        reference_grid=n,
        reference_m=closest,
        relative_speed_bound=2 * speed,
        reference_lower_bound_m=closest - speed / n,
    )


def payload(job):
    record, delta = job
    p = from_record(record)
    m = model()
    i = m.body("forearm_l").id
    m.body_mass[i] *= 1.0 + delta
    m.body_inertia[i] *= 1.0 + delta
    mj.mj_setConst(m, mj.MjData(m))
    # Slow both versions by the same factor to keep torque headroom.
    # The inner computed-torque servo sees the plant, the outer path does not.
    p = replace(p, duration=p.duration * 1.2)
    old = fly(p, steps=1600, plant=m, check=False)
    old.validate()
    c = Connection(m)
    keys = np.array(p.keys).reshape(3, 12)
    target = Rot.from_rotvec((rotation(p.start).inv() * rotation(p.goal)).as_rotvec() / p.cycles)
    if p.mount == "off":
        adjusted = repair_clearance(c, correct(c, keys, target), target)
        updated = replace(p, keys=tuple(adjusted.ravel()))
    else:
        h = Arc(c, keys, 640, p.duty).correction(target, p.moment)
        updated = replace(p, moment=tuple(h))
    new = fly(updated, steps=1600, plant=m)
    out = dict(name=p.name, left_forearm_change_pct=100 * delta, total_mass_kg=old.stats["mass_kg"])
    for label, result in [("nominal", old), ("replanned", new)]:
        for k in [
            "hold_error_deg",
            "final_omega_deg_s",
            "peak_torque_Nm",
            "propellant_kg",
            "positive_work_J",
        ]:
            out[label + "_" + k] = result.stats[k]
    return out


def spin_check(record):
    p = from_record(record)
    rows = []
    for enabled in [False, True]:
        out = fly(p, steps=2400, check=enabled, jets_disabled=not enabled)
        if not enabled:
            out.validate(stationary=False)
            if out.stats["final_omega_deg_s"] < 0.5:
                raise AssertionError("Unexpected angular momentum loss")
        a = out.data
        np.savez_compressed(
            DEST / ("spin_on.npz" if enabled else "spin_off.npz"),
            **{k: a[k] for k in ["t", "H", "integral", "qpos", "qvel", "hold", "error_deg"]},
        )
        rows.append(dict(jets_enabled=enabled, accepted=enabled, **out.stats))
    return rows


def evaluate(jobs=8):
    records = get_records()
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        tests = [
            (records[k], n)
            for k in ("dry", "vector", "sprint", "incoming")
            for n in (600, 1200, 2400, 4800)
        ]
        rows = list(pool.map(resolution, tests))
        save_csv(DEST / "refinement.csv", rows)
        checks = list(pool.map(dense_clearance, records.values()))
        save_csv(DEST / "clearance.csv", checks)
        tasks = [(records[k], d / 100) for k in ("dry", "vector") for d in (-10, -5, -1, 0, 1, 5, 10)]
        sensitivity = list(pool.map(payload, tasks))
        save_csv(DEST / "inertia.csv", sensitivity)
    spin = spin_check(records["incoming"])
    save_csv(DEST / "spin.csv", spin)
    print(
        f"Checked {len(rows)} step refinements, {len(sensitivity)} payloads, "
        f"{sum(c['points'] for c in checks)} clearances and two spin cases."
    )


if __name__ == "__main__":
    evaluate()
