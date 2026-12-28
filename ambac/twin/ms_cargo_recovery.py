"""Recover from an off-centre impulse during a measured, loaded arm stroke.

Keep the gripped mass in both the instantaneous impact map and the flight
controller. When the arm separates, only the remaining vehicle is propagated.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .build import write
from .condition import assemble
from .controller import Request, record_state
from .feedback_flight import rollout
from .impact import event
from .ms_aperture import Audit, HullExhaust, load_mesh, skins, transform
from .ms_cargo import GROUPS, MASS, OUT, equipment, inspect, placed
from .ms_separation import shell
from .ms_trim import FLIGHT
from .state_study import write_rows

EVENTS = {"free": {}, "lock": {"locked": ["elbow_r"]}, "loss": {"missing": ["right_arm"]}}
PULSES = {"low": 0.2, "high": 1.0}
MARK = 1.50


def transition(key, item, fault, scale):
    suffix, main, blocked = FLIGHT[key]
    arm = assemble(
        key + suffix,
        physical=True,
        ports=dict.fromkeys(blocked, 0.0),
        right_hand=dict(item=item, mass_kg=MASS),
    )
    with np.load(OUT / key / item / "loaded.npz") as z:
        i = np.argmin(abs(z["t"] - MARK))
        np.testing.assert_allclose(z["t"][i], MARK, atol=1.0e-10)
        initial = record_state(arm, z, i)
    hit = dict(
        point_local_m=[0.4, -0.9, 0.5],
        linear_Ns=(scale * arm.plant.gross * np.array([0.8, -1.0, 0.6])).tolist(),
    )
    change = event(initial, dict(impulse=hit, **EVENTS[fault]))
    job = dict(
        state=change["state"],
        options=dict(supply="native", vectoring=main, emergency=True, self_contact="allow"),
    )
    return change, job


def surface(arm, mesh, registration, obj, flight):
    p = arm.plant
    z = flight.series.copy()
    q = arm.expand(z["qpos"][:, 7:])
    z["qpos"] = np.c_[z["qpos"][:, :7], q]
    objects = skins(mesh, p, split=True)
    for k in arm.absent:
        objects.pop(k, None)
    if any(k in arm.absent for k, *_ in objects.seams):
        raise ValueError("Missing seam motion")
    if arm.right_hand:
        objects["payload"] = shell(placed(obj), obj.faces, np.zeros(3))
    check = HullExhaust(p, z, objects, flight.report["gimbal"]["ids"])
    log = Audit(z["t"])
    for i, t in enumerate(z["t"]):
        log.t = float(t)
        if arm.right_hand:
            x, A = check.pose["fore_r"]
            transform(objects["payload"], x[i], A[i])
        check.audit(i, log)
    grip = inspect(mesh, p, registration, obj, q) if arm.right_hand else None
    return dict(
        samples=len(z["t"]),
        clear=not log.incidents and (grip is None or (not grip["hits"] and grip["min_gap_m"] > 0)),
        grip=grip,
        **log.summary(),
    )


def run(spec):
    archive, root, key, item, fault, pulse, saturation, mitigate, clock20 = spec
    folder = root / key / item / fault / pulse
    folder.mkdir(exist_ok=True, parents=True)
    change, job = transition(key, item, fault, PULSES[pulse])
    if saturation:
        job["options"]["saturate_torque"] = True
    if mitigate:
        blocked = "rcs_pelvis" if key == "rx78" else "main_r"
        ports = job["state"]["ports"] | {blocked: 0.0}
        job["state"] = dict(job["state"], ports=ports)
    if clock20:
        job["options"]["control_ms"] = 20
    write(folder / "event.json", change)
    write(folder / "input.json", job)
    row = dict(
        machine=key,
        item=item,
        fault=fault,
        control_ms=job["options"].get("control_ms", 40),
        inhibited=blocked if mitigate else "",
        pulse=pulse,
        initial_spin_deg_s=float(np.linalg.norm(job["state"]["omega_body_deg_s"])),
        initial_speed_m_s=float(np.linalg.norm(job["state"]["velocity_m_s"])),
        mass_kg=change["after_kg"],
        release_kg=change["detached_kg"],
        latch_loss_J=change["latch_loss_J"],
        event_H_error_Nms=change["H_error_Nms"],
        event_P_error_Ns=change["P_error_Ns"],
        event_energy_error_J=change["energy_error_J"],
    )
    arm = Request.parse(job, online=True).craft
    results = []
    mesh = None
    for n, label in ((1, "coarse"), (2, "refined")):
        try:
            f = rollout(job, resolution=n)
        except (ValueError, ArithmeticError) as exc:
            r = dict(passed=False, reason=str(exc))
        else:
            if mesh is None:
                mesh = load_mesh(archive, key)
                reg, items = equipment(archive, key)
            if n == 1:
                f.save(folder)
            r = f.report
            r["surface"] = surface(arm, mesh, reg, items[item], f)
            if r["next_state"].get("right_hand") != arm.right_hand:
                raise ValueError("Unexpected payload change")
        write(folder / (label + ".json"), r)
        results.append(r)
    for u, lbl in zip(results, ["", "half_"], strict=True):
        row[lbl + "solved"] = u["passed"]
        row[lbl + "clear"] = u.get("surface", {}).get("clear")
        row[lbl + "error"] = u.get("reason")
        for name in ("cutoff_s", "fuel_kg", "target_error_deg", "hold_rate_deg_s", "hold_speed_m_s"):
            row[lbl + name] = u.get(name)
    row["accepted"] = all(r["passed"] and r["surface"]["clear"] for r in results)
    row["brief_pass"] = all(
        r["passed"]
        and r["surface"]["exposure"]["brief_ok"]
        and (
            r["surface"]["grip"] is None
            or (not r["surface"]["grip"]["hits"] and r["surface"]["grip"]["min_gap_m"] > 0)
        )
        for r in results
    )
    if saturation:
        for u, lbl in zip(results, ["", "half_"], strict=True):
            for field in ("requested_fraction", "applied_fraction", "active_s"):
                row[lbl + field] = u.get("saturation", {}).get(field)
    print(key, item, fault, pulse, row["solved"], row["half_solved"], row["accepted"], flush=True)
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path)
    p.add_argument("--output", type=Path)
    p.add_argument("--workers", type=int, default=6)
    p.add_argument(
        "--saturate", action="store_true", help="Replay high impulses with finite motor saturation"
    )
    p.add_argument(
        "--mitigate",
        action="store_true",
        help="Retry the strong-pulse failures with one change per vehicle",
    )
    p.add_argument(
        "--clock20", action="store_true", help="Use a 20 ms feedback period for the six arm-loss cases"
    )
    a = p.parse_args()
    if a.mitigate or a.clock20:
        a.saturate = True
        if a.output is None:
            a.output = OUT / (
                "mitigation20" if a.mitigate and a.clock20 else "clock20" if a.clock20 else "mitigation"
            )
    root = a.output or OUT / ("saturation" if a.saturate else "recovery")
    cases = [
        (a.archive, root, key, name, fault, pulse, a.saturate, a.mitigate, a.clock20)
        for key, group in GROUPS.items()
        for name in group
        if name != "chain"
        for fault in EVENTS
        for pulse in PULSES
        if not a.saturate or pulse == "high"
        if not (a.mitigate or a.clock20) or fault == "loss"
    ]
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(run, cases))
    write_rows("summary", rows, root)


if __name__ == "__main__":
    main()
