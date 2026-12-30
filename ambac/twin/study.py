"""Reproduce the common-plant study, ablations and continuous rollouts."""

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path as File

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from ..spatial import rotation
from . import OUT
from .authority import stance
from .build import write
from .clearance import audit
from .common import D2R, G0, ISP
from .effort import Vehicle
from .flight import AllocationError, flight, norm
from .pace import Timed, optimize, together
from .path import Course, Path
from .strategy import PREFERENCES, RIGS, Loss, Planner
from .turn import Arrival, Turn
from .vector import Limits, Steering, retime

FLIGHTS = OUT / "flights"
EXPERIMENTS = {
    **{
        r: [
            "range",
            "short",
            "fast",
            "saving",
            "common",
            "rigid",
            "pair",
            "pair_locked",
            "main",
            "leg",
            "rcs",
            "shoulder_off",
            "fixed_face",
            "weave",
            "arrival",
            "fine",
            "pure",
        ]
        for r in RIGS[:2]
    },
    RIGS[2]: ["range", "short", "fast", "common", "fine"],
}
CYCLES = {"flip": 0.0, "flip_mid": 0.002, "flip_eco": 0.015}
MIXED = {
    "mixed_base": None,
    "mixed_time": Loss(1, 0, 0),
    "mixed_fast": PREFERENCES["fast"],
    "mixed_mid": PREFERENCES["balanced"],
    "mixed_eco": PREFERENCES["saving"],
}
for _rig in RIGS[:2]:
    EXPERIMENTS[_rig].extend(MIXED)
    EXPERIMENTS[_rig].append("sequence")
EXPERIMENTS[RIGS[0]] += ["halfturn", "return_pose", *CYCLES]
POSTURES = {"omni_ready": "ready", "omni": "omni", "omni_deploy": "deploy"}
VECTOR = {
    "vector": ("range", Limits()),
    "vector_fast": ("range", Limits()),
    "vector_fine": ("range", Limits()),
    "vector_common": ("common", Limits()),
    "vector_short": ("short", Limits()),
    "vector_pack": ("range", Limits(leg_deg=0)),
    "vector_limb": ("range", Limits(main_deg=0)),
}
SLOWER = ("short_eco", "short_moving")
for _names in EXPERIMENTS.values():
    _names.extend(POSTURES)
    _names.extend(SLOWER)
    _names.extend(VECTOR)
STORE = {
    *VECTOR,
    "sequence",
    *MIXED,
    *SLOWER,
    *POSTURES,
    "range",
    "short",
    "fast",
    "saving",
    "common",
    "rigid",
    "pair",
    "pair_locked",
    "main",
    "leg",
    "rcs",
    "shoulder_off",
    "fixed_face",
    "weave",
    "arrival",
    "pure",
    "halfturn",
    "return_pose",
    *CYCLES,
}


def prefix(key, variant):
    return "kit" if variant == "kit" else key


def case(key, variant, name):
    return prefix(key, variant) + "_" + name


def jets(rig, z):
    """Actual change of thrust direction with respect to the torso.
    Count angle only when the same jet delivers at least 5% rated thrust.
    """
    A = rotation(z["qpos"][:, 3:7]).as_matrix()
    axis = np.einsum("nji,nkj->nki", A, z["axes"])
    delta = {}
    for i in np.flatnonzero(rig.leg & rig.usable):
        hit = z["u"][:, i] >= 0.05 * rig.caps[i]
        a = axis[hit, i]
        if len(a) < 2:
            continue
        # For unit directions the farthest vector is the one nearest its
        # antipode. Bound memory even for a long high-rate arrival trace.
        _, far = cKDTree(a).query(-a)
        chord = np.max(norm(a - a[far]))
        delta[rig.names[i]] = float(2 * np.arcsin(min(1.0, 0.5 * chord)) / D2R)
    dt = z["t"][1]
    u = z["u"]
    overlap = (u[:, rig.leg].sum(1) > 1000) & (u[:, rig.main].sum(1) > 1000)
    shoulder = np.array([n.startswith(("rcs_side_", "shoulder_")) for n in rig.names])
    return dict(
        active_arc_deg=delta,
        leg_arc_deg=max(delta.values(), default=0.0),
        paired_burn_s=float(overlap.sum() * dt),
        shoulder_kg=float(u[:, shoulder].sum() * dt / (ISP * G0)),
        peak_net_kN=float(norm(z["force"]).max() * 0.001),
        peak_joint_Nm=float(abs(z["tau"]).max()),
    )


def annotate(rig, z, s, gates):
    s.update(jets(rig, z))
    steering = None
    if rig.steering is not None:
        s["gimbal"] = rig.steering.report(rig, z)
        steering = {j: z["gimbal"][:, i] for i, j in enumerate(rig.steering.ids)}
    if rig.data.get("installation"):
        from .condition import assemble
        from .surfaces import available

        craft = assemble(rig.key)
        if rig.names != [jet.name for jet in craft.plant.ports]:
            raise ValueError("Mismatched installed actuator order")
        s.update(urdf_sha256=craft.spec["urdf_sha256"], survey_sha256=craft.spec["survey_sha256"])
        check = craft.audit(z["qpos"][:, 7:], z["u"] > 0.0, steering=steering)
        check["mesh_checked"] = bool(available(craft.plant) and np.any(z["u"] > 0))
    else:
        check = audit(rig.key, z["qpos"][:, 7:], z["u"] > 0.0, steering=steering)
    s["geometry"] = check
    s["passed"] = check["passed"] and s["hold_pass"]
    s["net_m"] = float(norm(z["com"][-1] - z["com"][0]))
    s["gates_s"] = np.asarray(gates).tolist()
    s["peak_speed_time_s"] = float(z["t"][norm(z["velocity"]).argmax()])
    s["j_fast"] = PREFERENCES["fast"].total(s["total_s"], s["fuel_kg"], s["work_kJ"])
    s["j_balanced"] = PREFERENCES["balanced"].total(s["total_s"], s["fuel_kg"], s["work_kJ"])
    s["j_saving"] = PREFERENCES["saving"].total(s["total_s"], s["fuel_kg"], s["work_kJ"])
    g = np.clip(np.rint(np.array(gates) / z["t"][1]).astype(int), 0, len(z["t"]) - 1)
    s["gates"] = [
        dict(
            t=float(z["t"][i]),
            m=float(z["arc"][i]),
            com=z["com"][i].tolist(),
            velocity=z["velocity"][i].tolist(),
            speed=float(norm(z["velocity"][i])),
            orientation=z["qpos"][i, 3:7].tolist(),
        )
        for i in g
    ]
    active = (z["arc"] > 0.05 * s["distance_m"]) & (z["arc"] < 0.95 * s["distance_m"])
    s["min_cruise_m_s"] = float(norm(z["velocity"][active]).min()) if active.any() else None
    s["blocked"] = list(rig.blocked)
    s["caps"] = rig.caps.tolist()
    s["ports"] = rig.names
    s["final_wxyz"] = z["qpos"][-1, 3:7].tolist()
    s["start_wxyz"] = z["qpos"][0, 3:7].tolist()
    s["end_pose_deg"] = (z["qpos"][-1, 7:] / D2R).tolist()
    s["end_pose_difference_deg"] = float(abs(z["qpos"][-1, 7:] - z["qpos"][0, 7:]).max() / D2R)
    s["reserve_end"] = float(
        np.min(
            np.minimum(z["qpos"][-1, 7:] - rig.range[0], rig.range[1] - z["qpos"][-1, 7:])
            / (rig.range[1] - rig.range[0])
        )
    )
    if np.any(z["u"] > 0):
        last = np.flatnonzero(z["u"].sum(1) > 0)[-1]
        s["last_jet_s"] = float(z["t"][last + 1])
    else:
        s["last_jet_s"] = 0.0
    return s


def save(folder, name, z, s, *, trace=True):
    folder = File(folder)
    folder.mkdir(exist_ok=True, parents=True)
    s["id"] = name
    write(folder / (name + ".json"), s)
    if trace:
        # Axes are reconstructible from qpos, gimbal (when present) and MJCF. Keep the
        # original integration grid and all other fields in float64.
        np.savez_compressed(folder / (name + ".npz"), **{k: a for k, a in z.items() if k != "axes"})
    print(
        name,
        round(s["total_s"], 3),
        round(s["speed_m_s"], 3),
        round(s["fuel_kg"], 3),
        round(s["work_kJ"], 3),
        s["passed"],
        flush=True,
    )


def simulate(
    rig,
    timed,
    *,
    T=None,
    goal=None,
    reset=False,
    resolution=1,
    metadata=None,
    cycle=None,
    turn_loss=None,
    follow=(),
    limits=None,
    vector_loss=None,
    relax_vector=False,
    on_selected=None,
):
    """Forecast a route. Offer only the final verified path for execution."""
    params = {} if metadata is None else metadata.copy()
    rig.steering = (
        Steering(rig, timed, limits, seconds=T) if timed is not None and limits is not None else None
    )
    if vector_loss is not None:
        if rig.steering is None or T is not None:
            raise ValueError(
                "Vector retiming needs a powered route, movable jets and an adjustable duration"
            )
        original = timed
        try:
            timed, rig.steering, params["vector_time"] = retime(
                rig, timed, rig.steering, vector_loss, relax_time=relax_vector
            )
        except (ArithmeticError, ValueError) as exc:
            params["vector_time"] = dict(selected="original", reason=str(exc))
        if timed is not original:
            # A novel clock must pass the same nonlinear closed-loop rollout.
            # Preserve the original feasible option for unusual custom routes.
            original_params = dict(params)

            def fallback(reason):
                old = original_params["vector_time"]
                original_params["vector_time"] = dict(old, selected="original", reason=reason)
                return simulate(
                    rig,
                    original,
                    goal=goal,
                    reset=reset,
                    resolution=resolution,
                    metadata=original_params,
                    cycle=cycle,
                    turn_loss=turn_loss,
                    follow=follow,
                    limits=limits,
                    on_selected=on_selected,
                )

    kwargs = dict(resolution=resolution)
    if timed is None:
        path = Turn(rig, goal, reset=reset, cycle=cycle, turn_loss=turn_loss, follow=follow)
        T = path.T
        kwargs.update(passive=True, settle=0.0)
        params.update(turn=path.info, jet_cut_s=0.0, transfer_s=0.0)
    else:
        params.update(course=asdict(timed.course), coefficients=timed.c.tolist())
        if goal is None:
            path = timed
            T = T or timed.seconds()
            params.update(transfer_s=T)
        else:
            if T is not None:
                raise ValueError("Arrival uses the certified transfer time")
            path = Arrival(rig, timed, goal, reset=reset, turn_loss=turn_loss, follow=follow)
            T = path.T
            kwargs.update(settle=0.0)
            params.update(turn=path.turn.info, transfer_s=path.route_s, jet_cut_s=path.jet_cut)
    steer = rig.steering
    # A route validated with the neutral axes can become infeasible if a
    # smoothed vector schedule redirects the nozzles. Re-run from the initial
    # state after any change. Never splice states across trials.
    while True:
        try:
            z, s = flight(rig, path, T, **kwargs)
        except AllocationError as exc:
            if steer is None or not steer.gain:
                if vector_loss is not None and timed is not original:
                    return fallback(str(exc))
                raise
            steer.retries.append(dict(allocation=str(exc)))
            steer.set_gain(steer.gain * 0.5 if steer.gain > 0.25 else 0.0)
            continue
        if timed is not None and goal is None:
            params.update(jet_cut_s=s["total_s"])
        if timed is not None and goal is not None:
            start = round(path.jet_cut / z["t"][1])
            if z["u"][start:].any():
                raise AssertionError("Unexpected thrust in terminal turn")
            params["terminal_work_kJ"] = float(
                (z["integrals"][-1, 7] - z["integrals"][start, 7]) * 0.001
            )
        s.update(params)
        annotate(rig, z, s, path.gates * T)
        if steer is None or s["passed"] or s["geometry"]["body"]:
            break
        if len(steer.retries) >= 8 and steer.gain:
            steer.retries.append(dict(fallback="neutral"))
            steer.set_gain(0.0)
            continue
        if not steer.restrict(rig, s["geometry"]["plume"]):
            break
    if not s["passed"] and vector_loss is not None and timed is not original:
        return fallback("refit verification failed")
    if on_selected and s["passed"]:
        return on_selected(rig, path, T, kwargs, params, z, s)
    return z, s


def run(job):
    key, variant, name = job
    file = case(*job)
    original = name
    if original in VECTOR:
        name, limits = VECTOR[original]
    if name in ("main", "leg", "rcs"):
        variant = name
    blocked = ("rcs_side_l", "rcs_side_r") if name == "shoulder_off" else ()
    rig = Vehicle(key, variant, blocked)
    c = Course()
    options = {}
    meta = dict(experiment=original)
    if original in VECTOR:
        options["limits"] = limits
        if original in ("vector_fast", "vector_fine"):
            options["vector_loss"] = PREFERENCES["fast"]
            meta.update(weights=asdict(PREFERENCES["fast"]))
            if original == "vector_fine":
                options["resolution"] = 2
        meta["fixed_reference"] = case(key, variant, name)
    if name == "sequence":
        timed = None
        targets = [[17, -21, 33], [28, -12, 28], [11, -6, 21], [24, -14, 15]]
        rotations = Rotation.from_euler("ZYX", targets, degrees=True)
        options.update(
            goal=rotations[0], follow=rotations[1:], turn_loss=PREFERENCES["fast"], resolution=6
        )
        meta.update(goal_zyx=targets[0], next_goals=targets[1:], weights=asdict(PREFERENCES["fast"]))
    elif name in MIXED:
        timed = None
        target = [17.0, -21.0, 33.0]
        options.update(
            goal=Rotation.from_euler("ZYX", target, degrees=True), turn_loss=MIXED[name], resolution=6
        )
        meta.update(goal_zyx=target, weights=asdict(MIXED[name]) if MIXED[name] else None)
    elif name in ("pure", "halfturn", "return_pose", *CYCLES):
        timed = None
        if name == "pure":
            options.update(goal=Rotation.from_rotvec(np.array([3.0, -11.0, 19.0]) * D2R), resolution=3)
        else:
            ypr = [180.0, 0.0, 0.0] if name != "return_pose" else [-20.0, 8.0, 4.0]
            options.update(goal=Rotation.from_euler("ZYX", ypr, degrees=True), reset=True, resolution=3)
            if name in CYCLES:
                options["cycle"] = dict(count=8, penalty=CYCLES[name], regularization=0.02, spread=-6.0)
    elif name in ("short", "fast", "saving", "arrival", *SLOWER):
        if name in ("short", *SLOWER):
            c = Course(length=60.0, turns=1)
        weights = "saving" if name in ("saving", *SLOWER) else "fast"
        timed, d = Planner().propose(
            rig, c, PREFERENCES[weights], relax_time=name in SLOWER, allow_rigid=name != "short_moving"
        )
        meta.update(learned=d, preference=weights)
        if name == "arrival":
            goal = timed.sample([1.0], 1.0).R[0] * Rotation.from_rotvec(
                np.array([3.0, -11.0, 19.0]) * D2R
            )
            options.update(goal=goal, resolution=3)
    elif name == "common":
        c = Course(shared=True)
        path = Path(key, c)
        coef, d = together([(Vehicle(k, v), Path(k, c)) for k, v in RIGS])
        timed = Timed(path, coef)
        meta["scaling"] = d
    elif name in ("pair", "pair_locked"):
        both = [(rig, Path(key, replace(c, fixed=x))) for x in (False, True)]
        coef, d = together(both)
        timed = Timed(both[int(name == "pair_locked")][1], coef)
        meta["scaling"] = d
    else:
        args = {}
        if name == "rigid":
            c = replace(c, fixed=True)
        if name == "fixed_face":
            c = replace(c, face=(35, -15, 12))
        if name in POSTURES:
            c = stance(replace(c, face=(35, -15, 12)), POSTURES[name])
            args = dict(n=185, count=20, verify=801)
        if name == "weave":
            c = replace(c, length=92.0, side=0.42, wave=0.05, weave=True)
            args = dict(n=185, count=22, verify=801)
        if name == "fine":
            options["resolution"] = 2
        timed, d = optimize(rig, Path(key, c), **args)
        meta["scaling"] = d
    z, s = simulate(rig, timed, metadata=meta, **options)
    save(FLIGHTS, file, z, s, trace=name in STORE and original != "vector_fine")
    return s


COLS = [
    "id",
    "key",
    "variant",
    "experiment",
    "transfer_s",
    "total_s",
    "drift_s",
    "distance_m",
    "net_m",
    "speed_m_s",
    "min_cruise_m_s",
    "fuel_kg",
    "main_kg",
    "sole_kg",
    "calf_kg",
    "kit_kg",
    "rcs_kg",
    "shoulder_kg",
    "work_kJ",
    "j_fast",
    "j_balanced",
    "j_saving",
    "peak_net_kN",
    "paired_burn_s",
    "leg_arc_deg",
    "peak_power_kW",
    "torque_frac",
    "speed_frac",
    "jet_frac",
    "reserve",
    "hold_error_m",
    "hold_error_deg",
    "hold_speed_m_s",
    "hold_rate_deg_s",
    "joint_drift_deg",
    "path_error_m",
    "path_error_deg",
    "P_error_Ns",
    "H_error_Nms",
    "energy_error_J",
    "passed",
]


def table():
    import json

    rows = []
    for (k, v), names in EXPERIMENTS.items():
        for name in names:
            p = FLIGHTS / (case(k, v, name) + ".json")
            if not p.exists():
                continue
            s = json.loads(p.read_text())
            d = {**s, **{g + "_kg": x for g, x in s["by_group"].items()}}
            rows.append({c: d.get(c) for c in COLS})
    with open(OUT / "summary.csv", "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=COLS)
        writer.writeheader()
        writer.writerows(rows)
    write(OUT / "summary.json", rows)
    fail = [r["id"] for r in rows if not r["passed"]]
    print("study", len(rows), "failed", fail, flush=True)
    if fail:
        raise ArithmeticError(fail)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--only", nargs="*")
    args = ap.parse_args()
    queue = [
        (k, v, n)
        for (k, v), names in EXPERIMENTS.items()
        for n in names
        if not args.only or n in args.only or case(k, v, n) in args.only
    ]
    if not queue:
        raise ValueError("No matching trial")
    with ProcessPoolExecutor(args.workers) as pool:
        list(pool.map(run, queue))
    table()
