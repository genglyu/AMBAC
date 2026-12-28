"""Paired verification of independent tethered hands during carrier manoeuvres."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .common import D2R
from .condition import assemble
from .feedback_flight import rollout
from .ms_aperture import replay
from .ms_latch import latch
from .ms_lines import RoutingError, audit, norm, swept_mesh
from .ms_model import FOLDER
from .ms_reel import Experiment
from .ms_rendezvous import Leg, Moving, Sortie
from .ms_tether import stats
from .ms_wire_checks import check
from .ms_wire_mesh import verify_wire
from .ms_wire_study import skin
from .state_study import write_rows

OUT = FOLDER / "turn"


def build_job(task, **hardware):
    return dict(mission=asdict(task), hardware=hardware)


def parse(job):
    if not isinstance(job, dict) or set(job) - {"mission", "hardware", "change", "plume", "line_scale"}:
        raise ValueError("Expected a mission and optional hardware or change")
    if job.get("plume", "strict") not in ("strict", "brief"):
        raise ValueError("Unknown plume policy")
    if any(not isinstance(v, dict) for k, v in job.items() if k != "plume"):
        raise ValueError("Expected JSON objects")
    if "line_scale" in job:
        lines = job["line_scale"]
        if set(lines) != {"l", "r"} or any(
            not isinstance(pair, (list, tuple))
            or len(pair) != 2
            or any(
                isinstance(x, bool) or not isinstance(x, (float, int)) or not np.isfinite(x) or x <= 0
                for x in pair
            )
            for pair in lines.values()
        ):
            raise ValueError("Expected positive [stiffness, damping] factors for both lines")
    mission = dict(job.get("mission", {}))
    try:
        default = Sortie()
        for k in ("left", "right"):
            if k in mission:
                mission[k] = replace(getattr(default, k), **mission[k])
        task = Sortie(**mission)
        drive = Experiment(pull=task.pull, **job.get("hardware", {}))
    except TypeError as exc:
        raise ValueError("Invalid rendezvous fields") from exc
    return task, drive


def suite():
    main = Sortie()
    cross = replace(
        main, left=Leg(22.0, 0.8, 0.0), right=Leg(22.0, 0.8, 0.0, 12.0, 4.0, 16.0, 0.50, 9.7)
    )
    cross = replace(cross, stations=tuple(map(tuple, Moving(cross).goals[::-1])))
    broad = replace(
        main, left=Leg(24.0, 1.0, 1.55), right=Leg(19.0, 1.6, -1.4, 12.0, 4.0, 16.0, 0.54, 9.7)
    )
    port = replace(main, left=Leg(24.0, 0.3, 1.4), right=Leg(18.0, 2.0, -1.0, 12.0, 4.0, 16.0, 0.5, 9.7))
    fast = replace(main, final_rate=(0.35, -0.6, 1.0), pull=12500.0)
    return {
        "turn": build_job(main),
        "fast": build_job(fast),
        "wide": build_job(replace(fast, taper=1.8), spread=28.5),
        "fast_clear": build_job(replace(fast, left=replace(fast.left, end_range=10.0))),
        "economy": build_job(replace(main, knots=(7.8, 18.0, 34.0), pull=9800.0)),
        "split": build_job(broad, spread=29.0),
        "asym": build_job(port, spread=29.0),
        "short": build_job(
            replace(main, first_v=(0.9, 0.5, 0.1), second_v=(0.28, -0.95, 0.36), pull=11200.0)
        ),
        "cross": build_job(replace(cross, reassign=False), spread=29.0),
        "swap": build_job(cross, spread=29.0),
        "swap_hot": build_job(cross),
        "late": build_job(replace(main, guide="chase")),
        "straight": build_job(replace(main, final_a=(0.0, 0.0, 0.0))),
        "passive": build_job(replace(main, assist=False), timeout=70.0),
        "feedback": build_job(main, mother="feedback"),
        "weaker": build_job(replace(main, pull=10800.0)),
        "narrow": build_job(broad, spread=28.0, reserve=0.015),
        "failure": build_job(main, disabled=("chest_l", "chest_r", "rcs_aux_10")),
    }


def angle_between(x, y):
    if norm(x) * norm(y) < 1.0e-12:
        return None
    return float(np.arctan2(norm(np.cross(x, y)), x @ y) / D2R)


def track(sim, z):
    t = z["t"]
    q = z["qpos"]
    R = Rotation.from_quat(q[:, 3:7], scalar_first=True)
    v = z["velocity"]
    w = z["qvel"][:, 3:6]
    path = [sim.path(s) for s in t]
    target = Rotation.from_matrix(np.stack([b.R for b in path]))
    z["goal_p"] = np.stack([b.p for b in path])
    z["goal_v"] = np.stack([b.v for b in path])
    z["goal_w"] = np.stack([b.w for b in path])
    z["goal_q"] = target.as_quat(scalar_first=True)
    error = (R.inv() * target).magnitude() / D2R
    pos = norm(z["com"] - z["goal_p"])
    z["tracking_deg"] = error
    z["tracking_m"] = pos
    speed = norm(v)
    rates = norm(w) / D2R
    a, b, c = sim.task.knots
    if getattr(sim, "command", {}).get("status") == "active":
        c = sim.path.end
    active = t >= a
    i, j = [np.argmin(abs(t - s)) for s in (b, c)]
    tail = t >= c
    schedules = {}
    events = {}
    rays = []
    fuel = z["integrals"][:, 11:13]
    for h in sim.hands:
        side = h.side
        g = h.route
        seq = {key: getattr(g, key) for key in ("start", "hold", "retract", "end", "intercept")}
        seq.update(
            distance=h.cfg.distance,
            outboard=h.cfg.offset,
            lift=float((g.station - g.arm) @ g.basis[:, 2]),
            target_m=g.station.tolist(),
            cutoff_in_socket_axes_m=(g.basis.T @ g.target).tolist(),
        )
        schedules[side] = seq
        ref = R.inv().apply(z["pod_" + side][:, :3] - z["com"]) - g.arm
        z["local_" + side] = ref @ g.basis
        rays.append(ref[np.argmin(abs(t - g.hold))])
        for key in ("clear_s", "capture_s", "miss_s"):
            if key in h.events:
                events[side + "_" + key[:-2]] = float(h.events[key])
    first = min(h.route.retract for h in sim.hands)
    returning = t >= first
    event_report = {}
    for key, ts in dict(events, turn=b, second=c, stop=t[-1]).items():
        if ts > t[-1] + 1e-5:
            continue
        k = np.argmin(abs(t - ts))
        # Average acceleration over the preceding 40 ms tick. Never
        # infer motion at latch from the (cleared) final control sample.
        begin = max(0, k - sim.stride)
        accel = (v[k] - v[begin]) / (t[k] - t[begin]) if k else np.zeros(3)
        event_report[key] = dict(
            t_s=float(t[k]),
            velocity_m_s=v[k].tolist(),
            speed_m_s=float(speed[k]),
            omega_deg_s=(w[k] / D2R).tolist(),
            spin_deg_s=float(rates[k]),
            acceleration_m_s2=accel.tolist(),
            norm_a_m_s2=float(norm(accel)),
            position_m=z["com"][k].tolist(),
            attitude_deg=float(R[k].magnitude() / D2R),
            pointing_error_deg=float(error[k]),
            position_error_m=float(pos[k]),
            impulse_Ns=float(fuel[k].sum()),
        )

    def peak(values, mask):
        return float(values[mask].max()) if mask.any() else None

    return dict(
        events=event_report,
        schedules=schedules,
        keys_s=[float(b), float(c)],
        max_tracking_deg=float(error.max()),
        max_error_m=float(pos.max()),
        max_powered_error_deg=peak(error, active),
        max_powered_error_m=peak(pos, active),
        max_return_deg=peak(error, returning),
        max_return_m=peak(pos, returning),
        max_tail_deg=peak(error, tail),
        max_tail_m=peak(pos, tail),
        path_m=float(norm(np.diff(z["com"], axis=0)).sum()),
        turn_deg=angle_between(v[i], v[j]) if t[-1] + 1e-6 >= c else None,
        spin_during_return_deg=float((R[np.argmax(returning)].inv() * R[-1]).magnitude() / D2R)
        if returning.any()
        else None,
        min_return_speed_m_s=float(speed[returning].min()) if returning.any() else None,
        min_return_spin_deg_s=float(rates[returning].min()) if returning.any() else None,
        hand_separation_deg=angle_between(*rays)
        if t[-1] >= max(h.route.hold for h in sim.hands)
        else None,
        speed_peak_m_s=float(speed.max()),
        speed_end_m_s=float(speed[-1]),
        final_error_deg=float(error[-1]),
        final_error_m=float(pos[-1]),
        final_spin_error_deg_s=float(norm(w[-1] - z["goal_w"][-1]) / D2R),
        final_velocity_error_m_s=float(norm(v[-1] - z["goal_v"][-1])),
    )


def resume(r, archive, dt, folder):
    req = r["lock"]["after_unlock"]
    job = dict(
        req, goal=dict(relative_rotvec_deg=[2.0, -4.0, 3.0], velocity_m_s=req["state"]["velocity_m_s"])
    )
    try:
        f = rollout(job, resolution=int(round(0.01 / dt)))
        out = {
            k: f.report[k]
            for k in (
                "passed",
                "cutoff_s",
                "fuel_kg",
                "target_error_deg",
                "hold_rate_deg_s",
                "hold_speed_m_s",
            )
        }
        if folder:
            write(folder / "resume.json", job)
            f.save(folder / "next")
        if archive:
            plant = assemble(req["state"]["vehicle"]).plant
            out["skin"] = replay(
                plant, skin(archive), f.series, f.report.get("gimbal", {}).get("ids", [])
            )
        return out
    except (ArithmeticError, ValueError) as exc:
        return dict(passed=False, error=str(exc))


def permits_edge(skin):
    """Only exhaust can use the brief edge allowance, never a solid or a cable."""
    return bool(
        skin["exposure"]["brief_ok"]
        and all(key.startswith(("measured/", "supplement/", "hand/")) for key in skin["hits"])
    )


def simulate(job, dt, archive=None, save=None, follow=False):
    task, hardware = parse(job)
    lines = job.get("line_scale")
    brief = job.get("plume") == "brief"
    try:
        if "change" in job:
            from .ms_redirect import Redirect

            sim = Redirect(task, dt, hardware, job["change"])
        else:
            sim = Moving(task, dt, hardware)
    except RoutingError as exc:
        return dict(
            status="blocked before launch",
            step_s=dt,
            plans=exc.plans,
            strict_pass=False,
            route_ok=False,
            **({"brief_pass": False} if brief else {}),
        )
    if lines is not None:
        # Only the plant's force law changes. Keep the precomputed
        # approaches, targets, pressure allocation and servo gains.
        for h in sim.hands:
            k, c = lines[h.side]
            h.cfg = replace(h.cfg, stiffness=hardware.stiffness * k, damping=hardware.damping * c)
    z = sim.run()
    r = check(sim, z, stats(sim, z))
    # Pointing relative to the departure orientation is intentional. Judge
    # the measured carrier against the moving reference instead of identity.
    r["tracking"] = g = track(sim, z)
    if "change" in job:
        r["change"] = sim.command
        r["change_applied"] = sim.command["status"] == "active"
        if r["change_applied"] and sim.change_order.via is not None:
            order = sim.change_order
            i = round(order.via_s / dt)
            errors = (
                [
                    float(norm(z["local_" + h.side][i] - point))
                    for h, point in zip(sim.hands, order.via, strict=True)
                ]
                if i < len(z["t"])
                else None
            )
            r["change"]["via_error_m"] = errors
            r["station_ok"] &= errors is not None and max(errors) <= 0.10
    r["config"] = asdict(sim.cfg)
    r["line_properties"] = {h.side: dict(k_N_m=h.cfg.stiffness, c_Ns_m=h.cfg.damping) for h in sim.hands}
    r["task"] = asdict(sim.task)
    r["plans"] = sim.plans
    r["stations_m"] = sim.goals.tolist()
    r["schedule_s"] = g["schedules"]
    for key in ("manoeuvre_peak_deg", "final_approach_peak_deg"):
        del r[key]
    r["cables"], extra = audit(sim, z)
    z.update(extra)
    r["release_J"] = sim.change["separation_work_J"]
    r["positive_drive_J"] = sum(
        r[k] for k in ("release_J", "initial_payout_energy_J", "reel_input_J", "collar_input_J")
    )
    r["tracks"] = bool(
        g["max_tracking_deg"] <= 0.25
        and g["max_error_m"] <= 0.05
        and g["final_error_deg"] <= 0.001
        and g["final_error_m"] <= 0.001
        and g["final_spin_error_deg_s"] <= 0.001
        and g["final_velocity_error_m_s"] <= 0.001
    )
    r["route_ok"] = bool(
        sim.reason == "ready"
        and r["station_ok"]
        and not r["proxy_hits"]
        and r["tracks"]
        and r["cables"]["ok"]
    )
    if archive:
        geometry = skin(archive)
        r["skin"] = verify_wire(geometry, hardware, z)
        r["swept"] = swept_mesh(geometry, sim, z)
        clear = not r["skin"]["hits"] and r["swept"]["clear"]
        admitted = clear or (brief and r["swept"]["clear"] and permits_edge(r["skin"]))
    else:
        clear = admitted = None
    if save:
        write(save / "release.json", sim.change)
        (save / "flight.xml").write_text(sim.xml + "\n")
        np.savez_compressed(save / "flight.npz", **z)
        np.savetxt(save / "tick_ms.csv", sim.tick_ms, header="ms", comments="")
    if r["route_ok"] and admitted is not False:
        r["lock"], coast = latch(sim, z)
        if brief and archive:
            used = {k: r["skin"]["exposure"][k] for k in ("jet_s", "full_s")}
            r["lock"]["at_lock"]["plume_used"] = used.copy()
            after = r["lock"]["after_unlock"]
            after["state"]["plume_used"] = used
            # Carry the debit, and require a clear subsequent turn.
            after["options"]["plume"] = "strict"
        if save:
            np.savez_compressed(save / "coast.npz", **coast)
            write(save / "after_unlock.json", r["lock"]["after_unlock"])
        if follow:
            r["continuation"] = resume(r, archive, dt, save)
    r["strict_pass"] = bool(r["route_ok"] and clear and "lock" in r) if archive else None
    if brief:
        r["brief_pass"] = bool(r["route_ok"] and admitted and "lock" in r) if archive else None
    if "change" in job:
        r["new_order_pass"] = r["change_applied"] and r.get("brief_pass", r["strict_pass"])
    return r


def one(args):
    name, job, archive, root, follow = args
    folder = root / name
    folder.mkdir(exist_ok=True, parents=True)
    # Reusing a custom output directory after a rejected run should never
    # leave the preceding trial's successful coast or continuation behind.
    if (folder / "input.json").is_file():
        for filename in (
            "result.json",
            "refined.json",
            "release.json",
            "flight.xml",
            "flight.npz",
            "tick_ms.csv",
            "coast.npz",
            "after_unlock.json",
            "resume.json",
            "next/feedback.json",
            "next/flight.npz",
            "next/next_state.json",
            "next/plant.xml",
            "next/request.json",
            "next/tick_ms.csv",
        ):
            (folder / filename).unlink(missing_ok=True)
    write(folder / "input.json", job)
    records = []
    for step, label in ((0.01, "result"), (0.005, "refined")):
        r = simulate(job, step, archive, folder if label == "result" else None, follow)
        write(folder / (label + ".json"), r)
        records.append(r)
    print(
        name, records[0]["status"], *(a.get("brief_pass", a["strict_pass"]) for a in records), flush=True
    )


def summarize(name, r, fine):
    policy = "brief_pass" if "brief_pass" in r else "strict_pass"
    accepted = None if any(a[policy] is None for a in (r, fine)) else all(a[policy] for a in (r, fine))
    line = dict(
        id=name,
        status=r["status"],
        accepted=accepted,
        step10=r[policy],
        step5=fine[policy],
        first_pairing=" ".join(r["plans"][0]["problems"]),
        assigned="-".join(str(x) for x in r["plans"][-1]["order"]) if "tracking" in r else "",
    )
    if policy == "brief_pass":
        line.update(policy="brief", strict10=r["strict_pass"], strict5=fine["strict_pass"])
    if "tracking" not in r:
        return line
    g = r["tracking"]
    for n in (
        "duration_s",
        "max_displacement_m",
        "max_mother_deg",
        "final_omega_deg_s",
        "max_tension_N",
        "max_reel_W",
        "max_reel_m_s",
        "mother_fuel_kg",
        "hand_fuel_kg",
        "total_fuel_kg",
        "positive_drive_J",
        "peak_P_error_Ns",
        "peak_H_error_Nms",
        "peak_energy_error_J",
        "control_ms_p95",
        "station_ok",
        "tracks",
        "route_ok",
        "peak_jet_fraction",
    ):
        line[n] = r[n]
    for n in (
        "path_m",
        "turn_deg",
        "max_tracking_deg",
        "max_error_m",
        "max_return_deg",
        "max_return_m",
        "min_return_speed_m_s",
        "min_return_spin_deg_s",
        "speed_end_m_s",
        "hand_separation_deg",
    ):
        line[n] = g[n]
    for k, v in r["hands"].items():
        line[k + "_entry_mm"] = v["arrival"]["radial_m"] * 1000.0 if "arrival" in v else None
        line[k + "_captured_s"] = v.get("capture_s")
        line[k + "_station_error_m"] = v["station_error_m"]
    c = r["cables"]
    hot = r.get("skin", {})
    f = hot.get("first_hit_s")
    return dict(
        line,
        lines_ok=c["ok"],
        min_gap_m=c["clearance_m"],
        max_turn_deg=c["max_turn_deg"],
        brake_fraction=r["loads"]["peak_brake_fraction"],
        max_twist_deg=max(b["max_twist_deg"] for b in c["sides"].values()),
        line_Nm=r["loads"]["peak_combined_line_Nm"],
        first_hit_s=f,
        contact=" ".join(k for k, v in hot.get("hits", {}).items() if v["first_s"] == f),
        swept=r.get("swept", {}).get("clear"),
        projection_m=r.get("lock", {}).get("projection_m"),
        next_pass=r.get("continuation", {}).get("passed"),
        next_angle_deg=r.get("continuation", {}).get("target_error_deg"),
        half_time_s=fine["duration_s"],
        half_fuel_kg=fine["total_fuel_kg"],
    )


def collect(root, tests):
    rows = []
    for k in tests:
        path = root / k
        if (path / "refined.json").is_file():
            job, r, h = [
                json.loads((path / (n + ".json")).read_text()) for n in ("input", "result", "refined")
            ]
            if job != json.loads(json.dumps(tests[k])):
                raise ValueError("Input has changed: " + k)
            rows.append(summarize(k, r, h))
    write_rows("summary", rows, root)
    print(len(rows), "conditions,", sum(x["accepted"] is True for x in rows), "full mesh passes")
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--only", nargs="+")
    p.add_argument("--input", type=Path, help="Separate --output required with an edited input")
    p.add_argument("--output", type=Path)
    p.add_argument("--summarise", action="store_true")
    p.add_argument("--follow", action="store_true", help="Run the post-latch turn on custom trials")
    a = p.parse_args()
    if a.input and (a.only or not a.output):
        p.error("For a custom trial specify --output and do not use --only")
    if not a.output and not (a.archive or a.summarise):
        p.error("Supply --archive to rebuild official trials, or --output for a numerical run")
    tests = {"custom": json.loads(a.input.read_text())} if a.input else suite()
    if a.only and set(a.only) - set(tests):
        p.error("Choose --only from " + ", ".join(tests))
    root = a.output or OUT
    root.mkdir(exist_ok=True, parents=True)
    if not a.summarise:
        seq = [
            (
                k,
                v,
                a.archive,
                root,
                a.follow
                or k
                in ("turn", "fast", "wide", "fast_clear", "swap", "economy", "split", "asym", "failure"),
            )
            for k, v in tests.items()
            if not a.only or k in a.only
        ]
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(one, seq))
    collect(root, tests)


if __name__ == "__main__":
    main()
