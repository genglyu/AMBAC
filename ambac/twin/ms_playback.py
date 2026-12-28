"""Small local-coordinate samples of the surveyed trim, shield and reel studies."""

import numpy as np
from scipy.spatial.transform import Rotation

from .common import D2R, G0, ISP, articulated
from .condition import assemble
from .ms_model import FOLDER
from .ms_module import CAP
from .ms_release import components
from .ms_trials import read
from .ms_trim import FLIGHT
from .payload import articulated_elbow


def tidy(x, places=5):
    return np.asarray(x).round(places).tolist()


def prepare(base, p):
    marks = []
    for reg in p.registration:
        m = dict(reg)
        if "samples" not in m:
            m["samples"] = p.rings[m.get("candidate", m["name"])]["samples"]
        marks.append(m)
    return dict(
        ports=p.data["ports"],
        marks=marks,
        pose=p.q.tolist(),
        armour=base.get("armour", {}),
        boxes={n: b["boxes"] for n, b in p.blocks.items() if b["boxes"]},
        inhibited=p.data.get("inhibited", {}),
    )


def coords(z, ix, summary):
    q = z["qpos"][ix]
    return dict(
        t=tidy(z["t"][ix], 4),
        base=tidy(q[:, 3:7], 9),
        q=tidy(q[:, 7:], 8),
        angle=tidy(Rotation.from_quat(q[:, 3:7], scalar_first=True).magnitude() / D2R, 8),
        speed=tidy(np.linalg.norm(z["velocity"][ix], axis=1), 7),
        spin=tidy(np.linalg.norm(z["qvel"][ix, 3:6], axis=1) / D2R, 6),
        ids=[],
        summary=summary,
    )


def throttle(z, ix, frames):
    frames.update(
        u=tidy(z["u"][ix] * 0.001, 8),
        fuel=tidy(z["integrals"][ix, 9] / (G0 * ISP), 6),
        work=tidy(z["integrals"][ix, 7] * 0.001, 5),
    )


def trim(key, trial, variant):
    d = FOLDER / "trim" / f"{key}_{trial}_{variant}"
    row = read(d / "feedback.json")
    mesh = read(d / "mesh.json")
    if not (mesh["both_pass"] if "both_pass" in mesh else not mesh["hits"]):
        raise ValueError("Exhaust conflict in " + d.name)
    s = dict(
        time=row["cutoff_s"],
        fuel=row["fuel_kg"],
        work=row["work_kJ"],
        hit=mesh["exposure"],
        variant=variant,
        trial=trial,
    )
    if d.name == "zaku_reverse_brief":
        response = read(FOLDER / "trim" / "edge" / "response.json")
        s["intercept"] = {r["id"]: r["axial_impulse_Ns"] for r in response}
    with np.load(d / "flight.npz") as z:
        t = z["t"]
        windows = [
            np.arange(max(0, int(v["first_s"] * 100) - 2), min(len(t), int(v["last_s"] * 100) + 3))
            for v in s["hit"]["pairs"].values()
        ]
        ix = np.unique(
            np.r_[
                np.arange(0, len(t), 4),
                len(t) - 1,
                np.concatenate(windows) if windows else np.array([], int),
            ]
        )
        frames = coords(z, ix, s)
        throttle(z, ix, frames)
        if "gimbal" in z:
            frames.update(
                ids=row["gimbal"]["ids"], gimbal=tidy(z["gimbal"][ix], 8), lip=tidy(z["lip"][ix], 8)
            )
    return frames


def guard(kind, branch=False):
    d = FOLDER / "trim" / "guard"
    if branch:
        d = d / "branch"
    summary = read(d / "results.json")
    row = summary[kind]
    s = dict(
        mounts=summary["shoulder_mounts"],
        time=row["total_s"],
        route=row["route_s"],
        clear=row["first_continuously_clear_s"],
        work=row["work_kJ"],
        fuel=row["fuel_kg"],
        peak=row["peak_angle_deg"],
        cover=row["initial_direction_cover"],
    )
    with np.load(d / (kind + ".npz")) as z:
        t = z["t"]
        ix = np.unique(np.r_[np.arange(0, len(t), 4), np.argmin(abs(t - s["clear"])), len(t) - 1])
        frames = coords(z, ix, s)
        throttle(z, ix, frames)
        frames.update(
            clear=z["left_clear"][ix].tolist(),
            shoulder=tidy(z["shoulder_mouth"][ix], 7),
            reaction=tidy(z["shoulder_reaction"][ix], 7),
        )
    return frames


def wire(p, case, *, moving=False):
    d = FOLDER / ("turn" if moving else "tether") / case
    row = read(d / "result.json")
    if (
        not row["strict_pass"]
        or not (read(d / "refined.json") if moving else row["half"])["strict_pass"]
    ):
        raise ValueError("Uncertified tether demo")
    release = read(d / "release.json")
    names = [j.name for j in p.ports]
    s = dict(
        time=row["duration_s"],
        schedule=row["schedule_s"],
        fuel=row["total_fuel_kg"],
        driveWork=row["positive_drive_J"] * 0.001,
        pull=row["config"]["pull"],
        maxAngle=row["max_mother_deg"],
        reach=row["config"]["distance"],
        cap=CAP,
        out=max(h["clear_s"] for h in row["hands"].values()),
        latch=max(h["capture_s"] for h in row["hands"].values()),
        entry=max(h["arrival"]["radial_m"] for h in row["hands"].values()),
        after=row["lock"]["post_coast_omega_deg_s"],
    )
    with np.load(d / "flight.npz") as file:
        z = dict(file)
    t = z["t"]
    peak = np.max([z["tension_" + side] for side in row["hands"]], axis=0)
    ix = np.unique(
        np.r_[
            np.arange(0, len(t), 4),
            np.arange(0, 41),
            np.argmax(peak),
            np.flatnonzero(abs(t - s["latch"]) <= 0.4),
            len(t) - 1,
        ]
    )
    if moving:
        g = row["tracking"]
        c = row["cables"]
        stress = (
            FOLDER
            / "turn"
            / ("reserve/stress" if case.startswith(("bridge/", "reserve/")) else "stress")
            / "summary.json"
        )
        tests = [v for v in read(stress) if v["id"] == case] if stress.exists() else []
        s.update(
            keys=g["keys_s"],
            turn=g["turn_deg"],
            arc=g["path_m"],
            minGap=c["clearance_m"],
            ending=row["final_omega_deg_s"],
            maxBraid=c["max_turn_deg"],
            capture={side: r["capture_s"] for side, r in row["hands"].items()},
            tilt=row["final_angle_deg"],
            assigned=row["plans"][-1]["order"],
            disabled=row["config"]["disabled"],
            stress=[sum(v["accepted"] for v in tests), len(tests)],
        )
        events = [s["out"], *s["keys"], *s["capture"].values()]
        if "change" in row:
            if not row["new_order_pass"]:
                raise ValueError("Missing carrier change")
            r = row["change"]
            s["update"] = [r["order"]["request_s"], r["effective_s"]]
            events.extend(s["update"])
            if "inertial_s" in r:
                s["settle"] = [round(r["inertial_s"][side][1], 4) for side in ("l", "r")]
                events.extend(s["settle"])
            if "via_s" in r["order"]:
                s["via"] = dict(
                    t=r["order"]["via_s"],
                    offsets=r["order"]["via"],
                    error=r["via_error_m"],
                    velocity=r["order"]["second_v"],
                    direction=case.split("/")[-2].upper(),
                )
                events.append(s["via"]["t"])
            elif "new_cutoff_s" in r:
                # Measure the largest return-leg payout from the stored reel
                # history. Include its boundaries and peak speed in playback.
                first, last = (np.argmin(abs(t - v)) for v in (r["effective_s"], s["capture"]["l"]))
                left = z["line_l"][first:last]
                end = first + np.argmax(left - np.minimum.accumulate(left))
                start = first + np.argmin(z["line_l"][first : end + 1])
                if end > start:
                    top = start + np.argmax(z["speed_l"][start:end])
                    interval = [round(float(t[k]), 4) for k in (start, top, end)]
                    s["payout"] = dict(
                        t=interval,
                        meters=float(z["line_l"][end] - z["line_l"][start]),
                        delay=r["order"]["delay_s"],
                    )
                    events.extend(interval)
        for h in s["schedule"].values():
            events.extend([h[n] for n in ("start", "hold", "retract", "end")])
        # Keep all phase boundaries and valve ticks near capture. These are
        # display samples only. All checks run on the original RK4 clocks.
        ix = np.unique(
            np.r_[
                np.arange(0, len(t), 16 if case in ("turn", "redirect/v3_w1") else 20),
                np.arange(0, 41, 2),
                *[np.argmax(z["tension_" + side]) for side in row["hands"]],
                *[
                    func(z[k + side])
                    for side in row["hands"]
                    for k, func in (
                        ("speed_", np.argmax),
                        ("speed_", np.argmin),
                        ("guide_deg_", np.argmax),
                        ("eye_deg_", np.argmax),
                    )
                ],
                len(t) - 1,
                [np.argmin(abs(t - u)) for u in events],
                *[np.flatnonzero(abs(t - v) < 0.56)[::4] for v in s["capture"].values()],
            ]
        )
        s["time"] = round(s["time"], 4)
        s["capture"] = {k: round(v, 4) for k, v in s["capture"].items()}
    frames = coords(z, ix, s)
    if moving:
        start = z["com"][0]
        frames.update(
            world=tidy(z["qpos"][ix, :3] - start, 5),
            tracks=[tidy(z[key][ix, :3] - start, 5) for key in ("com", "pod_l", "pod_r")],
            posError=tidy(z["tracking_m"][ix] * 1e3, 4),
            error=tidy(z["tracking_deg"][ix], 7),
            braid=tidy(z["pair_deg"][ix], 5),
            gap=tidy(z["cable_clearance"][ix], 5),
        )
    root = z["qpos"][ix, :7]
    inv = Rotation.from_quat(root[:, 3:], scalar_first=True).inv()

    def relative(v):
        return inv.apply(v[ix, :3] - root[:, :3])

    frames.update(
        pods={},
        lines={},
        fuel=tidy(z["integrals"][ix, 11:13].sum(1) / (G0 * ISP), 5),
        moment=tidy(np.linalg.norm(z["load_moment"][ix], axis=1) * 0.001, 5),
    )
    np.testing.assert_allclose(frames["fuel"][-1], s["fuel"], atol=0.00001)
    levels = np.zeros((len(ix), len(names)))
    levels[:, [names.index(n) for n in row["port_names"]]] = z["u"][ix]
    frames["ids"] = [names.index(n) for n in row["gimbal"]["names"]]
    axes = [z["gimbal"][ix]]
    sites = [z["lip"][ix]]
    for side in row["hands"]:
        pod = z["pod_" + side]
        local = inv * Rotation.from_quat(pod[ix, 3:7], scalar_first=True)
        centre = components(p, side)[0]["com"]
        pos = relative(pod) - local.apply(centre)
        frames["pods"][side] = tidy(np.column_stack([pos, local.as_quat()]), 9)
        jets = release["units"][side]["port_names"]
        ids = [names.index(n) for n in jets]
        levels[:, ids] = z["forces_" + side][ix]
        frames["ids"].extend(ids)
        axes.append(z["axes_" + side][ix])
        sites.append(np.broadcast_to([p.ports[i].pos for i in ids], axes[-1].shape))
        frames["lines"][side] = dict(
            start=tidy(relative(z["tip_" + side]), 7),
            end=tidy(relative(z["end_" + side]), 7),
            force=tidy(z["tension_" + side][ix] * 0.001, 6),
            paid=tidy(z["line_" + side][ix], 5),
            axial=tidy(z["axial_" + side][ix], 5),
            radius=tidy(z["radial_" + side][ix], 9 if moving else 6),
            drive=tidy(z["speed_" + side][ix], 5),
            stretch=tidy(z["range_" + side][ix] - z["line_" + side][ix], 6),
        )
        if moving:
            frames["lines"][side]["bend"] = tidy(
                np.maximum(z["guide_deg_" + side], z["eye_deg_" + side])[ix], 5
            )
    frames.update(
        u=tidy(levels * 0.001, 5 if moving else 7),
        gimbal=tidy(np.concatenate(axes, axis=1), 7 if moving else 8),
        lip=tidy(np.concatenate(sites, axis=1), 7 if moving else 8),
    )
    return frames


def equipment_samples(key, reg):
    out = {}
    for label, item in reg["items"].items():
        d = FOLDER / "gear" / key / label
        if not item["rigid"]:
            out[label] = dict(
                summary=dict(still=True, time=0.0, span=max(item["span_m"])), t=[0.0], ids=[]
            )
            continue
        info = read(d / "result.json")
        if not all(info[j]["valid"] for j in ("loaded", "loaded_half")):
            raise ValueError("Unverified equipment move")
        a, b = info["loaded"], info["reuse"]
        summary = dict(
            time=a["total_s"],
            route=a["route_s"],
            span=max(item["span_m"]),
            mass=reg["load_kg"],
            gap=min(x["surface"]["min_gap_m"] for x in info.values()),
            corrected=a["peak_angle_deg"],
            reuse=b["peak_angle_deg"],
            work=a["work_kJ"],
            oldWork=b["work_kJ"],
        )
        tracks = []
        for mode in ("loaded", "reuse"):
            with np.load(d / (mode + ".npz")) as z:
                if z["u"].any():
                    raise ValueError("Expected passive gear study")
                ix = np.arange(0, len(z["t"]), 4)
                frames = coords(z, ix, summary)
                frames["work"] = tidy(z["integrals"][ix, 7] * 0.001, 5)
                tracks.append(frames)
        out[label] = dict(tracks[0], reuse=tracks[1])
    return out


def contact_samples(dest, z, info, guard_work):
    """Branch at unlock, before the nominal swing reaches its midpoint."""
    data = read(dest / "result.json")
    events = data["contact"]["episodes"]
    if not data["passed"] or not events or set(data["surface"]["contacts"]) - {"shield/adapter"}:
        raise ValueError("The early release requires a resolved latch collision")
    release = data["release_s"]
    j = int(np.argmin(abs(z["t"] - release)))
    np.testing.assert_allclose(z["t"][j], release, atol=1e-10)
    with np.load(dest / "flight.npz") as a:
        for key in ("qpos", "qvel", "shield", "twist"):
            np.testing.assert_allclose(z[key][j], a[key][0], atol=1e-8, rtol=1e-9)
        t = a["t"]
        np.testing.assert_allclose(np.diff(t), 0.001, atol=1e-9)
        np.testing.assert_allclose(t[-1], info["end"], atol=1e-9)
        # Resolve each millisecond near the impact. Keep the nominal
        # 10 ms and 40 ms sampling grid for the rest of the movement.
        ix = np.unique(
            np.r_[np.arange(0, 180), np.arange(180, 640, 10), np.arange(640, len(t), 40), len(t) - 1]
        )
        for key, value in z.items():
            if key == "integrals":
                tail = np.repeat(value[j : j + 1], len(ix), axis=0)
                tail[:, 7] += a["positive"][ix]
            elif key in ("latched", "u"):
                tail = np.zeros((len(ix), *value.shape[1:]), dtype=value.dtype)
            else:
                tail = a[key][ix]
            z[key] = np.concatenate((value[:j], tail))
        info["impact"] = dict(
            release=round(release, 3),
            first=round(events[0]["start_s"], 3),
            last=round(events[-1]["end_s"], 3),
            impulse=data["contact_Ns"],
            delta=data["carrier_delta_m_s"],
            depth=data["depth_mm"],
            residual=data["final_deg"],
        )
        info["work"] = float(z["integrals"][-1, 7] * 0.001)
        info["stroke"] = info["work"] - guard_work
        info["recoil"] = data["final_speed_m_s"]
        info["peak"] = float(
            Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True).magnitude().max() / D2R
        )
        return t, np.linalg.norm(a["impulse"], axis=1)


def armed_samples(item, action):
    """Replay the integrated split in a common frame and optionally append braking."""
    from .ms_armed import OUT, local_shield

    standard = action == "standard"
    early = action == "early"
    if early and item != "rifle":
        raise ValueError("Only the rifle was tested with early release")
    root = OUT / "standard" / item if standard else OUT / item / ("throw" if early else action)
    row = read(root / "result.json")
    final = read(root / "refined.json")
    if not row["strict_pass"] or not final["strict_pass"]:
        raise ValueError("Unverified shield move")
    info = dict(
        action=action,
        time=row["cut_s"],
        end=row["total_s"],
        start=row["start_s"],
        guard=row["guard_s"],
        hold=row["guard_hold_s"],
        mid=round(row["mid_s"], 4),
        release=row["release_s"] is not None,
        proxyCover=row["cover"],
        cover=final["surface"]["mesh_cover_half"],
        twist=final["guard_deg"][2],
        peak=final["peak_angle_deg"],
        work=final["work_kJ"],
        stroke=final["stroke_work_kJ"],
        recoil=final["carrier_speed_m_s"],
        gap=row["surface"]["min_gap_m"],
        nearest=round(row["surface"]["nearest_s"], 4),
        carrier_kg=final["gross_kg"] - final["shield_kg"],
        plate_kg=final["shield_kg"],
    )
    keys = ("t", "qpos", "shield", "twist", "shoulder_clear", "shield_gap", "integrals", "u", "qvel")
    with np.load(root / "flight.npz") as a:
        dt = row["step_s"]
        t = a["t"]
        mid = round(info["mid"] / dt)
        ix = np.unique(
            np.r_[
                np.arange(0, len(t), round(0.04 / dt)),
                np.arange(round(info["start"] / dt), round(info["time"] / dt), round(0.01 / dt)),
                mid - 1,
                mid + 1,
                [round(7.518 / dt)] if early else [],
                np.argmin(a["shield_gap"]),
                len(t) - 1,
            ]
        ).astype(int)
        z = {k: a[k][ix] for k in keys}
        z["velocity"] = a["core_velocity"][ix]
        z["latched"] = a["latched"][ix]
    if z["u"].any():
        raise ValueError("The first stage must have zero thrust")
    if early:
        impulse = contact_samples(OUT / "recontact/boss-080_2", z, info, row["guard_work_kJ"])
    ids = []
    if action in ("throw", "gentle", "early"):
        folder = OUT / "recontact/feedback/boss_stop" if early else OUT / "stop" / (item + "_" + action)
        stop = read(folder / "result.json")
        if not stop["strict_pass"] or not read(folder / "refined.json")["strict_pass"]:
            raise ValueError("Unverified braking")
        info["stop"] = dict(
            cut=round(info["end"] + stop["cutoff_s"], 4),
            fuel=stop["fuel_kg"],
            blocked=list(stop["request"]["state"]["ports"]),
        )
        ids = stop["gimbal"]["ids"]
        with np.load(folder / "flight.npz") as b:
            for key in ("qpos", "qvel", "shield", "twist"):
                np.testing.assert_allclose(z[key][-1], b[key][0], atol=1e-8, rtol=1e-9)
            ix = np.arange(0, len(b["t"]), round(stop["control_s"] / stop["step_s"]))
            if ix[-1] != len(b["t"]) - 1:
                raise ValueError("Off-clock coast")
            for key in ("lip", "gimbal"):
                z[key] = np.repeat(b[key][:1], len(z["t"]), axis=0)
            for key in z:
                if key == "latched":
                    tail = np.zeros(len(ix), bool)
                else:
                    tail = b[key][ix]
                    if key in ("integrals", "t"):
                        tail += z[key][-1]
                z[key] = np.concatenate([z[key][:-1], tail])
    ix = slice(None)
    frames = coords(z, ix, info)
    throttle(z, ix, frames)
    if early:
        frames["contact"] = tidy(np.interp(z["t"], *impulse, left=0), 3)
    center, U = local_shield(z)
    frames.update(
        world=tidy(z["qpos"][:, :3], 9),
        plate=tidy(np.c_[center, Rotation.from_matrix(U).as_quat()], 9),
        free=(~z["latched"]).tolist(),
        clear=z["shoulder_clear"].tolist(),
        gap=tidy(z["shield_gap"], 6),
        shieldY=tidy(z["twist"][:, 1], 7),
        coreY=tidy(z["velocity"][:, 1], 7),
        shieldSpin=tidy(np.linalg.norm(z["twist"][:, 3:], axis=1) / D2R, 5),
        ids=ids,
    )
    if ids:
        for key in ("lip", "gimbal"):
            frames[key] = tidy(z[key], 8)
    return frames


DRAW_ACTIONS = ("draw", "powered", "quick")


def rush_samples(name, *, variant=None):
    """Keep every valve boundary and denser launch and latch samples."""
    from .ms_armed import DURATION, local_shield

    src_dir = FOLDER / "armed/rush"
    root = src_dir / "retimed" / variant if variant else src_dir / name
    if name in DRAW_ACTIONS:
        root = src_dir.parent / name
    a = read(root / "result.json")
    b = read(root / "refined.json")
    if not (a["strict_pass"] and b["strict_pass"] and a["name"] == b["name"] == name):
        raise ValueError("Cannot play an unverified dash")
    dt = a["dt_s"]
    pickup = a.get("pickup")
    dense = DURATION if pickup else a["turn_start_s"]
    with np.load(root / "flight.npz") as src:
        t = src["t"]
        ix = np.unique(
            np.r_[
                np.arange(0, len(t), round(0.04 / dt)),
                np.arange(0, round(dense / dt), round((0.04 if variant else 0.01) / dt)),
                [] if not pickup else round(pickup["grasp_s"] / dt) + np.arange(-1, 2),
                [
                    round(a[k] / dt)
                    for k in ("blade_s", "ignition_s", "cut_s", "t30_s", "t60_s", "t100_s")
                ],
                [] if a["release_s"] is None else round(a["release_s"] / dt) + np.arange(-1, 2),
                len(t) - 1,
            ]
        ).astype(int)
        z = {
            k: src[k][ix]
            for k in (
                "t",
                "qpos",
                "qvel",
                "velocity",
                "u",
                "integrals",
                "com",
                "shield",
                "twist",
                "latched",
                "lit",
                "lip",
                "gimbal",
                "along",
                "error",
                "pointing_deg",
                "shield_gap",
                "shoulder_clear",
            )
        }
        if pickup:
            z["grasped"] = src["grasped"][ix]
    info = dict(
        action=name,
        turn=a["config"]["turn_s"],
        variant=variant,
        time=a["cut_s"],
        release=a["release_s"],
        start=a["turn_start_s"],
        blade=a["blade_s"],
        ignition=a["ignition_s"],
        t30=a["t30_s"],
        t60=a["t60_s"],
        turnFuel=b["turn_fuel_kg"],
        accel=b["acceleration_m_s2"],
        target=b["requested_deg"],
        shieldSpeed=b["shield_speed_m_s"],
        shieldSpin=b["shield_spin_deg_s"],
        work=b["joint_work_kJ"],
        burstFuel=b["burst_fuel_kg"],
        speed=b["cut_speed_m_s"],
        closed=a["config"]["closed"],
        gate=a["closed_from_s"],
    )
    idx = slice(None)
    frames = coords(z, idx, info)
    if pickup:
        frames["grasped"] = z["grasped"].tolist()
        info.update(
            reach=pickup["reach_s"],
            grip=pickup["grasp_s"],
            pull=pickup["slide_m"],
            withdrawn=pickup["clear_s"],
        )
        if overlap := b.get("overlap"):
            info.update(
                settled=overlap["trim_s"],
                moreClosed=a["config"]["inhibit_after_grip"],
                footGap=overlap["foot_gap_m"],
                peakError=overlap["peak_after_grip_deg"],
            )
    throttle(z, idx, frames)
    center, A = local_shield(z)
    frames.update(
        world=tidy(z["qpos"][:, :3], 9),
        plate=tidy(np.c_[center, Rotation.from_matrix(A).as_quat()], 9),
        free=(~z["latched"]).tolist(),
        lit=z["lit"].tolist(),
        ids=[0, 3],
        tracks=[tidy(z[k][:, :3], 7) for k in ("com", "shield")],
        clear=z["shoulder_clear"].tolist(),
        gap=tidy(z["shield_gap"], 6),
        error=tidy(z["error"], 7),
        aim=tidy(z["pointing_deg"], 6),
        along=tidy(z["along"], 5),
        gimbal=tidy(z["gimbal"], 8),
        lip=tidy(z["lip"], 8),
    )
    return frames


def revised(key, base):
    p = assemble(key + FLIGHT[key][0]).plant
    data = prepare(base, p)
    data["blocked"] = {}
    for suffix in ("", "_cant") if key in ("rx78", "zaku") else ("",):
        c = assemble(p.profile + suffix)
        if suffix:
            data["aimed"] = c.spec["ports"]
        for label, table, q in (("ready", "openings", c.q), ("datum", "openings_zero", 0 * c.q)):
            hits = {
                r["port"]: r["collisions"]
                for r in read(FOLDER / "trim" / (table + ".json"))
                if r["vehicle"] == c.name and r["collisions"]
            }
            proxy = c.audit(q, c.vehicle("native").usable)
            data["blocked"][label + suffix] = dict(hits=list(proxy["plume"]), skin=hits)
    data["disabled"] = FLIGHT[key][2]
    data["trim"] = {
        k: trim(key, *which)
        for k, which in dict(
            screen=("reverse", "screen"), spin=("spin", "screen"), brief=("reverse", "brief")
        ).items()
    }
    if key == "zeong":
        data["trim"]["deployed"] = trim(key, "lateral", "deployed")
        data["turn"] = {
            k: wire(p, k, moving=True) for k in ("turn", "wide", "economy", "split", "swap", "failure")
        }
        data["turn"]["redirect"] = wire(p, "redirect/v3_w1", moving=True)
        data["turn"]["inbound"] = wire(p, "bridge/medium_268", moving=True)
        data["turn"]["reserve"] = wire(p, "reserve/large_308", moving=True)
        data["turn"]["via"] = wire(p, "via/h01/via", moving=True)
        data["turn"]["margin"] = wire(p, "via/margin/u15/via", moving=True)
        data["tether"] = {k: wire(p, k) for k in ("dual", "left", "economy", "quick", "reach")}
        folder = FOLDER / "tether" / "trade"
        chart = read(folder / "selection.json")
        stress = read(folder / "sensitivity" / "summary.json")
        chart["designs"] = []
        for row in read(folder / "summary.json"):
            if not row["pareto"]:
                continue
            name = row["id"]
            # One point on the tradeoff curve is already a main comparison.
            ref = "economy" if name == "cruise_mid_1700" else name
            if ref == name:
                data["tether"][ref] = wire(p, "trade/" + name)
            s = data["tether"][ref]["summary"]
            actual = [s["fuel"], s["time"], s["driveWork"]]
            np.testing.assert_allclose(
                actual, [row["total_fuel_kg"], row["duration_s"], row["positive_drive_J"] * 0.001]
            )
            tests = [d for d in stress if d["id"] == name]
            if len(tests) != 6:
                raise ValueError("Missing held-out tests for " + name)
            reserve = min(
                45.0 - v
                for v in [
                    row["gate_error_mm"],
                    *[t["peak_entry_mm"] for t in tests if t["peak_entry_mm"] is not None],
                ]
            )
            chart["designs"].append(
                dict(
                    ref=ref,
                    name=name,
                    cost=actual,
                    pull=row["pull"],
                    arrival=row["arrival"],
                    margin=reserve if all(t["accepted"] for t in tests) else None,
                )
            )
        data["trade"] = chart
    if key in ("rx78", "zaku"):
        reg = read(FOLDER / "gear" / key / "registration.json")
        data["equipment"] = reg
        data["gear"] = equipment_samples(key, reg)
    if key == "rx78":
        data["guard"] = {k: guard(k) for k in ("ambac", "isolated", "rcs")}
        data["guard"].update(branch=guard("ambac", True), branch_rcs=guard("rcs", True))
        data["arm"] = articulated(articulated_elbow(p.joints))
        from .ms_armed import ITEMS, MODES

        data["armed"] = {
            item: {mode: armed_samples(item, mode) for mode in (*MODES, "standard")} for item in ITEMS
        }
        data["armed"]["rifle"]["early"] = armed_samples("rifle", "early")
        from .common import fk
        from .ms_model import GRIP_PROFILE, RACK_PROFILE, SABER_PROFILE
        from .ms_rush import CASES
        from .ms_rush_scores import SCALES
        from .ms_saber import grip

        sab = assemble(SABER_PROFILE).plant.data["left_hilt"]
        data["leftHilt"] = sab
        data["rush"] = {name: rush_samples(name) for name in CASES}
        runs = FOLDER / "armed/rush"
        catalog = read(runs / "retimed/catalog.json")
        data["retimed"] = {r["id"]: rush_samples(r["name"], variant=r["id"]) for r in catalog}
        data["dashCosts"] = dict(
            scales=SCALES,
            rows=read(runs / "crossings.json"),
            catalog=catalog,
            baseline={k: track["summary"]["turn"] for k, track in data["rush"].items()},
            unavailable=[
                [r["name"], r["turn_s"]]
                for r in read(runs / "window.json")
                if r["status"] == "infeasible"
            ],
        )
        # The rack case adds a wrist and changes its initial mass distribution.
        # Do not pair its 60 m time with the pre-gripped timing menu.
        palm = assemble(GRIP_PROFILE).plant
        rack = assemble(RACK_PROFILE).plant.data["rack"]
        x, R = fk(palm.joints[:6], grip(palm))["palm_l"]
        data["drawRig"] = dict(
            arm=articulated(palm.joints),
            rack=palm.data["rack"],
            stored=rack["boxes"],
            rest=dict(rotation=R.tolist(), translation_m=x.tolist()),
            boxes={link: palm.parts[link][:1] for link in ("fore_l", "palm_l")},
        )
        drawing = DRAW_ACTIONS
        for name in drawing:
            data["rush"][name] = rush_samples(name)
        data["drawCosts"] = dict(
            draw=True,
            scales=SCALES,
            catalog=[],
            baseline={k: data["rush"][k]["summary"]["ignition"] for k in drawing},
            settled={
                k: data["rush"][k]["summary"].get("settled", data["rush"][k]["summary"]["ignition"])
                for k in drawing
            },
            rows=[
                dict(a, name=k)
                for k in drawing
                for a in read(FOLDER / "armed" / k / "result.json")["crossings"]
            ],
        )
        data["shieldRig"] = read(FOLDER / "gear/rx78/shield.json")
        data["shield"] = read(FOLDER / "trim" / "guard" / "results.json")["plate"]
    return data
