"""Replay the loaded trials and compare the same pose with and without payload inertia."""

import json

import numpy as np
from scipy.spatial.transform import Rotation

from .common import D2R, fk
from .condition import template
from .ms_aperture import gap, hits, load_mesh, skins, transform
from .ms_cargo import equipment
from .ms_carrier import CASES, loaded
from .ms_carry_plan import OUT, prepare
from .ms_course import measure, motion
from .ms_gravity import model
from .ms_inputs import UNPACKED
from .ms_separation import shell
from .ms_shield import registered
from .ms_stride import EFFORT, execute, vehicle

# Shared by both items on each chassis, including the feedback ablation.
GAINS = {"rx78": (0.35, 1.5), "zaku": (0.42, 1.5)}


def samples(case, m, z):
    spec = loaded(case)[1]
    q = z["qpos"]
    root = Rotation.from_quat(q[:, 3:7], scalar_first=True)
    arm = Rotation.from_euler("YXZ", -q[:, 11:14])
    elbow = Rotation.from_euler("y", -q[:, 14:15])
    axis = (root * arm * elbow).apply(np.array(spec["axis"])[:, 0])
    error = np.rad2deg(np.arctan2(np.linalg.norm(axis[:, 1:], axis=1), axis[:, 0]))
    # Keep the base, joint angles and world frame fixed in the counterfactual.
    # Only the two forearm mass moments change.
    bare = vehicle(case.key)
    moment = np.zeros((len(q), 3))
    for side in ["l", "r"]:
        i = m.body("fore_" + side).id
        dm = m.body_mass[i] - bare.body_mass[i]
        if dm == 0:
            continue
        k = m.jnt_qposadr[m.joint("shoulder_pitch_" + side).id]
        u = Rotation.from_euler("YXZ", q[:, k : k + 3] * ([-1, 1, 1] if side == "l" else [-1, -1, -1]))
        r = Rotation.from_euler("y", -q[:, k + 3 : k + 4])
        p = m.body_ipos[i] * m.body_mass[i] - bare.body_ipos[i] * bare.body_mass[i]
        moment += dm * q[:, :3] + root.apply(
            dm * m.body_pos[i - 3] + u.apply(dm * m.body_pos[i] + r.apply(p))
        )
    delta = (moment - z["com"] * (m.body_mass.sum() - bare.body_mass.sum())) / bare.body_mass.sum()
    force = None
    if "brace" in spec:
        b = spec["brace"]
        sep = m.body_pos[m.body("fore_r").id] + elbow.apply(b["band"]) - b["pad"]
        force = b["k_N_m"] * np.maximum(0, b["rest_m"] - np.linalg.norm(sep, axis=1))
    return error, delta, force


def metrics(case, m, z):
    a, shift, force = samples(case, m, z)
    t = z["t"]
    idx = a.argmax()
    q = z["qpos"]
    tau = z["tau"]
    stats = dict(
        rms_deg=np.sqrt(np.mean(a * a)),
        p95_deg=np.percentile(a, 95),
        peak_deg=a[idx],
        peak_s=t[idx],
        mean_shift_m=shift.mean(0).tolist(),
        peak_shift_m=np.linalg.norm(shift, axis=1).max(),
        right_elbow_rom_deg=np.ptp(q[:, 14]) / D2R,
        right_shoulder_pitch_rom_deg=np.ptp(q[:, 11]) / D2R,
        peak_right_motor_fraction=np.max(abs(tau[:, 4:8]) / EFFORT[4:8]),
        peak_right_shoulder_pitch_MNm=np.max(abs(tau[:, 4])) * 1e-6,
        right_arm_positive_MJ=np.maximum(tau[:-1, 4:8] * np.diff(q[:, 11:15], axis=0), 0).sum() * 1e-6,
    )
    if force is not None:
        stats["brace_kN"] = [force.min() / 1000, force.mean() / 1000, force.max() / 1000]
    return stats


def mesh_check(case, q):
    """Check the registered shell triangles, except the gripping wrist and fingers."""
    p = template(model(case.key)[0])
    mesh = load_mesh(UNPACKED, case.key)
    bodies = skins(mesh, p)
    reg, weapons = equipment(UNPACKED, case.key)
    v, f, bones, _ = mesh
    bodies["fore_r"] = shell(v, f[(bones[f] == reg["elbow"]).all(1)], p.pivots["elbow_r"])
    item = weapons[case.item]
    spec = loaded(case)[1]
    gun = shell(item.vertices @ np.array(spec["axis"]).T + spec["held_m"], item.faces, np.zeros(3))
    loads = {"fore_r": gun}
    if case.shield_kg:
        info, v, f = registered(UNPACKED)
        loads["fore_l"] = shell(v + info["center_m"], f, np.zeros(3))
    poses = fk(p.joints, q[:, 7:])
    collisions = {}
    nearest = np.inf
    for i in range(len(q)):
        pose = {k: (x[i], r[i]) for k, (x, r) in poses.items()}
        for k, obj in bodies.items():
            if k != "seam":
                transform(obj, *pose[k])
        bodies.move(pose)
        for link, payload in loads.items():
            transform(payload, *pose[link])
            for k, obj in bodies.items():
                if hits(obj, payload):
                    collisions.setdefault(link + "/" + k, i)
        if case.shield_kg and hits(gun, loads["fore_l"]):
            collisions.setdefault("shield/gun", i)
        if case.shoulder:
            nearest = min(nearest, gap(gun, bodies["upper_r"]))
    return dict(
        samples=len(q), intersections=collisions, shoulder_min_m=nearest if case.shoulder else None
    )


def record(case, z):
    m = vehicle(case)
    motion(case.key, z, m=m, path=OUT / (case.name + ".json"), mount=loaded(case)[1])


def control_trial(case):
    """Ablate only the feedback term. The feedforward plan retains its aim objective."""
    d = json.loads((OUT / (case.name + "-plan.json")).read_text())
    ref, g = prepare(case, np.array(d["x"]), np.array(d["f"]), strength=GAINS[case.key][0], weight=0.0)
    dt = 0.00025
    m = vehicle(case, dt)
    try:
        z = execute(m, ref, g, dt, servo=GAINS[case.key][1])
    except ArithmeticError as error:
        row = dict(passed=False, reason=str(error))
    else:
        row = measure(case.key, m, z)
        row["equipment"] = metrics(case, m, z)
        row["mesh"] = mesh_check(case, z["qpos"][:: round(0.005 / dt)])
        row["passed"] = row["passed"] and not row["mesh"]["intersections"]
    (OUT / (case.name + "-control.json")).write_text(json.dumps(row, indent=2, allow_nan=False) + "\n")
    print(
        case.name,
        "no direction feedback",
        row["passed"],
        row.get("reason", row.get("equipment")),
        flush=True,
    )


def run(case):
    d = json.loads((OUT / (case.name + "-plan.json")).read_text())
    ref, g = prepare(case, np.array(d["x"]), np.array(d["f"]), strength=GAINS[case.key][0])
    rows = []
    primary = None
    for dt in [0.00025, 0.000125, 0.0005]:
        m = vehicle(case, dt)
        z = execute(m, ref, g, dt, servo=GAINS[case.key][1])
        row = measure(case.key, m, z)
        row["equipment"] = metrics(case, m, z)
        print(case.name, dt, row["passed"], row["equipment"], flush=True)
        if dt == 0.00025:
            row["mesh"] = mesh_check(case, z["qpos"][:: round(0.005 / dt)])
            print(row["mesh"], flush=True)
            if row["mesh"]["intersections"]:
                raise ArithmeticError("Equipment intersects body")
            primary = z
        if not row["passed"]:
            raise ArithmeticError(f"{case.name} failed at {dt}s")
        rows.append(row)
    record(case, primary)
    (OUT / (case.name + "-checks.json")).write_text(json.dumps(rows, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    import sys

    for name in sys.argv[1:] or CASES:
        run(CASES[name])
        control_trial(CASES[name])
