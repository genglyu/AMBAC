"""Assemble a standalone Chinese motion laboratory from measured samples."""

import csv
import json
import sys
from dataclasses import asdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ambac.boost import VISIBLE
from ambac.branches import AXES, CARRIERS
from ambac.origin import RANGE_DEG, Layout, dexterous
from ambac.origin_controls import DEST
from ambac.origin_data import accumulate, motion, playback, rows, serial
from ambac.release import minus_shield
from ambac.soles import model as feet
from ambac.tracking import tracking_playback

ROOT = Path(__file__).resolve().parents[1]

VIEW = ROOT / "viewer" / "origin"


def read(path):
    return json.loads((DEST / path).read_text())


def number(v):
    if v in ("True", "False"):
        return v == "True"
    if not v:
        return None
    try:
        return float(v)
    except ValueError:
        return v


def table(name):
    with (DEST / name).open(encoding="utf8") as stream:
        return [{k: number(v) for k, v in row.items()} for row in csv.DictReader(stream)]


def rest(frames, m, hold, plate=None, gap=None):
    more = rows(m, hold[:, 0], hold[:, 1 : m.nq + 1], hold[:, m.nq + 1 :], plate=plate, gap=gap)
    return accumulate(frames, more)


def release(name, sweep=False):
    a = np.load(DEST / "release" / (name + ".npz"))
    rec = read("release/" + name + ".json")
    model = dexterous()
    core = dexterous(minus_shield(Layout()))
    s = rec["stats"]
    pre_v = a["pre_qvel"]
    history = rows(
        model,
        a["pre_t"],
        a["pre_qpos"],
        pre_v,
        integral=a["pre_integral"],
        power=np.maximum(a["pre_tau"] * pre_v[:, 6:], 0).sum(1),
        count=116,
    )
    n = len(a["post_t"])
    v = a["free_qvel"][:n]
    post = rows(
        core,
        a["post_t"],
        a["free_qpos"][:n],
        v,
        integral=a["post_integral"],
        power=np.maximum(a["post_tau"] * v[:, 6:], 0).sum(1),
        plate=a["free_free"][:n],
        gap=a["free_gap"][:n],
        count=116,
    )
    history = accumulate(history, post)
    if not sweep:
        i = slice(n - 1, None)
        end = rows(
            core,
            a["free_t"][i] - a["free_t"][n - 1],
            a["free_qpos"][i],
            a["free_qvel"][i],
            plate=a["free_free"][i],
            gap=a["free_gap"][i],
            count=140,
        )
        history = accumulate(history, end)
    return dict(stats=s, frames=history, split=rec["split"])


def handover(name):
    model = dexterous(minus_shield(Layout()))
    rec = read("release/handover/" + name + ".json")
    a = np.load(DEST / "release" / "handover" / (name + ".npz"))
    n = len(a["jet_force"])
    base = release("brake", True)
    frames = rows(
        model,
        a["t"][:n],
        a["hull"][:n],
        a["hull_v"][:n],
        integral=a["integral"],
        power=a["power"],
        forces=a["jet_force"],
        plate=a["plate"][:n],
        gap=a["gap"][:n],
        count=200,
    )
    tail = rows(
        model,
        a["t"][n - 1 :] - a["t"][n - 1],
        a["hull"][n - 1 :],
        a["hull_v"][n - 1 :],
        plate=a["plate"][n - 1 :],
        gap=a["gap"][n - 1 :],
    )
    f = accumulate(base["frames"], accumulate(frames, tail))
    return dict(stats=rec["stats"], frames=f, split=base["split"], goal=rec["plan"]["goal"])


def acceleration(name):
    rec = read("boost/" + name + ".json")
    m = feet(pitch=rec["stats"]["pitch_deg"])
    a = np.load(DEST / "boost" / (name + ".npz"))
    f = []
    for j in ("0_", "1_"):
        if j + "t" in a:
            f = accumulate(
                f,
                rows(
                    m,
                    a[j + "t"],
                    a[j + "qpos"],
                    a[j + "qvel"],
                    integral=a[j + "integral"],
                    power=a[j + "power"],
                    forces=a[j + "jet_force"],
                    count=146,
                ),
            )
    if "hold" in a:
        f = rest(f, m, a["hold"])
    return dict(stats=rec["stats"], levels=rec["levels"], frames=f, axis=rec["body_axis"])


def combined(name):
    rec = read("combined/" + name + ".json")
    a = np.load(DEST / "combined" / (name + ".npz"))
    hull = feet(minus_shield(Layout()), 90.0)
    f = []
    for i in range(5):
        k = str(i) + "_"
        m = hull if i else feet(pitch=90.0)
        v = rows(
            m,
            a[k + "t"],
            a[k + "qpos"],
            a[k + "qvel"],
            integral=a[k + "integral"],
            power=a[k + "power"],
            forces=a[k + "jet_force"],
            count=120 if i != 2 else 20,
            plate=a[k + "plate"] if i else None,
            gap=a[k + "gap"] if i else None,
        )
        f = accumulate(f, v)
    f = rest(f, hull, a["hold"], plate=a["coast_plate"], gap=a["coast_gap"])
    if abs(f[-1][0] - 2.0 - rec["stats"]["flight_s"]) > 2.0e-5:
        raise ValueError("Missing phase in throw-to-boost replay")
    return dict(stats=rec["stats"], frames=f, axis=rec["unit_axis"])


def turn(name):
    folder = "extended" if (DEST / "extended" / (name + ".json")).is_file() else "plans"
    trace = "traces" if folder == "plans" else folder
    rec = read(folder + "/" + name + ".json")
    return playback(rec, np.load(DEST / trace / (name + ".npz")), 240)


def pair():
    data = read("orbit/circle.json")
    a = np.load(DEST / "orbit" / "trajectory.npz")
    return dict(stats=data["stats"], frames=a["frames"].tolist())


def course(name):
    prefix = "course/" + name
    rec = read(prefix + ".json")
    plan = rec["plan"]
    a = np.load(DEST / (prefix + ".npz"))
    m = feet(pitch=90.0)
    values = []
    for i in range(7):
        k = str(i) + "_"
        chunk = rows(
            m,
            a[k + "t"],
            a[k + "qpos"],
            a[k + "qvel"],
            integral=a[k + "integral"],
            power=a[k + "power"],
            forces=a[k + "jet_force"],
            count=len(a[k + "t"]),
        )
        for row, v in zip(chunk, a[k + "com_vel"], strict=True):
            row.extend([*np.round(v, 8), 60000.0])
        values = accumulate(values, chunk)
    h = a["hold"]
    last = rows(m, h[:, 0], h[:, 1 : m.nq + 1], h[:, m.nq + 1 :])
    for row in last:
        row.extend(values[-1][59:])
    values = accumulate(values, last)
    if abs(values[-1][0] - rec["stats"]["total_s"] - 2.0) > 1.0e-5:
        raise ValueError("Mismatched course timing")
    return dict(
        stats=rec["stats"],
        frames=values,
        stages=rec["stages"],
        target=plan["goal"],
        weights=plan["options"]["weights"],
        goal=rec["stages"][-1]["goal"],
    )


def depletion(name):
    rec = read("course/tank/" + name + ".json")
    a = np.load(DEST / "course" / "tank" / (name + ".npz"))["trace"]
    m = feet(pitch=90.0)
    chunk = rows(m, a[:, 0], a[:, 1:28], a[:, 28:54], power=a[:, 75], forces=a[:, 63:75], count=len(a))
    for row, t in zip(chunk, a, strict=True):
        row[27] = round(float(np.linalg.norm(t[57:60])), 7)
        row[28] = round(float(t[76] * 0.001), 6)
        row[29] = round(float(t[77]), 6)
        row[31] = round(float(np.linalg.norm(t[60:63]) * 0.001), 8)
        row[32:35] = np.round(t[54:57], 7).tolist()
        row.extend([*np.round(t[57:60], 8), round(t[78], 6)])
    stages = []
    for i, r in enumerate(rec["stages"]):
        stages.append(
            dict(
                name=r["phase"],
                start_s=r["start_s"],
                duration_s=r["duration_s"],
                end_s=r["start_s"] + r["duration_s"],
                powered=i % 2 == 1,
                velocity_m_s=r["v_m_s"],
                attitude_error_deg=r["attitude_error_deg"],
                propellant_kg=r["propellant_kg"] - (rec["stages"][i - 1]["propellant_kg"] if i else 0.0),
                positive_work_J=r["work_J"] - (rec["stages"][i - 1]["work_J"] if i else 0.0),
            )
        )
    s = rec["stats"]
    stats = dict(
        **s,
        total_s=s["elapsed_s"],
        burn_s=sum(x["duration_s"] for x in stages[1::2]),
        clearance_m=s["min_separation_m"],
        end_speed_m_s=s["speed_m_s"],
        hold_omega_deg_s=s["omega_deg_s"],
        tank=True,
    )
    base = read("course/full90.json")
    return dict(
        stats=stats,
        stages=stages,
        frames=chunk,
        target=base["plan"]["goal"],
        goal=base["stages"][-1]["goal"],
    )


def redirection(name):
    rec = read("retarget/" + name + ".json")
    m = dexterous()
    frames = []
    with np.load(DEST / "retarget" / (name + ".npz")) as a:
        for i in range(2):
            k = str(i) + "_"
            frames = accumulate(
                frames,
                rows(
                    m,
                    a[k + "t"],
                    a[k + "qpos"],
                    a[k + "qvel"],
                    integral=a[k + "integral"],
                    power=a[k + "power"],
                    forces=a[k + "jet_force"],
                    count=210,
                ),
            )
        frames = rest(frames, m, a["hold"])
    stats = rec["stats"]
    if abs(frames[-1][0] - stats["total_s"] - stats["hold_s"]) > 1.0e-5:
        raise ValueError("Bad timing for " + name)
    item = name.split("/")[-1]
    if item.startswith("wait_"):
        stats.update(switch_fraction=0.35, switch_s=0.35 * stats["nominal_s"])
    if "angle_deg" not in stats:
        stats = dict(
            stats,
            angle_deg=float(item.split("_")[2 if item.startswith(("over_", "wait_")) else 1]),
            axis=item.split("_")[0] if name.startswith("verified/") else "diag",
        )
    return dict(
        stats=stats,
        frames=frames,
        method=rec.get("method", "wait" if item.startswith("wait_") else "tail"),
        goal=rec["proposal"]["goal"],
        first=rec["old_goal"],
    )


def tracked(name):
    record = read("tracking/" + name + ".json")
    with np.load(DEST / "tracking" / (name + ".npz")) as data:
        return tracking_playback(record, data)


def proxies(m):
    """Exact collision primitives in the link frames, independently of the illustrative covers."""
    result = []
    for i in range(m.ngeom):
        name = m.geom(i).name
        link = m.body(m.geom_bodyid[i]).name
        p = m.geom_pos[i].tolist()
        q = m.geom_quat[i].tolist()
        if name == "shield":
            link = "shield"
            p = [0.0, 0.0, 0.0]
            q = [1.0, 0.0, 0.0, 0.0]
        if name == "hand_load":
            link = "tool"
        result.append([name, link, int(m.geom_type[i]), p, q, m.geom_size[i].tolist()])
    return result


def omni(records):
    from ambac.omni import playback as full_motion
    from ambac.omni_map import read_map
    from ambac.verniers import OUT, valves

    lab = read("omni/index.json")
    lab["ports"] = {k: [asdict(v) for v in valves(k == "collar")] for k in ("arm", "collar")}
    lab["times"] = table("omni/times.csv")
    lab["curves"] = table("omni/curves.csv")
    lab["coupled"] = read("omni/coupled.json")
    lab["either"] = read("omni/policy.json")["either_loss"]
    lab["maps"] = {}
    for n in lab["stances"]:
        for k in lab["mounts"]:
            r = read_map(n, k)
            lab["maps"][n + "_" + k] = {
                a: v for a, v in r.items() if a not in ("force_ball", "moment_ball", "q")
            }
    for k in lab["cases"]:
        rec = read("omni/flights/" + k + ".json")
        with np.load(OUT / "flights" / (k + ".npz")) as data:
            records[k] = full_motion(rec, data)
    return lab


def dataset():
    records = {f.stem: turn(f.stem) for f in (DEST / "plans").glob("*.json")}
    records.update({f.stem: turn(f.stem) for f in (DEST / "extended").glob("*.npz")})
    single = sorted(x.stem for x in (DEST / "limb").glob("solo_*.npz"))
    for key in single:
        rec = read("limb/" + key + ".json")
        with np.load(DEST / "limb" / (key + ".npz")) as data:
            records[key] = playback(rec, data, max(320, 96 * rec["stats"]["cycles"]))
    records.update({k: release(k) for k in ("brake", "swing", "radial", "yaw", "unlatch")})
    records.update({k: handover(k) for k in ("correct", "coast")})
    records.update({k: acceleration(k) for k in VISIBLE})
    records["retain"] = dict(
        stats=read("release/retain.json")["stats"],
        frames=motion(np.load(DEST / "release" / "retain.npz"), count=260),
    )
    records["orbit"] = pair()
    records.update(
        {
            key: combined(name)
            for key, name in (("cascade", "new"), ("matched", "matched"), ("reuse", "old"))
        }
    )
    for parent in CARRIERS:
        for axis in AXES:
            k = parent + "_" + axis
            rec = read("branches/" + k + ".json")
            records[k] = playback(rec, np.load(DEST / "branches" / (k + ".npz")), 100)
    records.update({"route_" + k: course(k) for k in read("course/index.json")["cases"]})
    records["route_fixed"] = course("fixed/fast")
    records.update({"tank_" + k: depletion(k) for k in ("blind", "balance", "adapt")})
    edit = table("retarget/verified.csv")
    records.update({"edit_" + rec["request"]: redirection("verified/" + rec["request"]) for rec in edit})
    records.update(
        {
            "edit_" + k: redirection(k)
            for k in (
                "diag_3_35_95",
                "diag_3_35_75",
                "diag_3_35_0",
                "wait_diag_3",
                "diag_6_35_95",
                "diag_6_35_75",
                "diag_6_35_0",
                "wait_diag_6",
            )
        }
    )
    feedback = read("tracking/index.json")["cases"]
    records.update({key: tracked(key) for key in feedback})
    shells = dict(
        base=proxies(dexterous()),
        middle=proxies(dexterous(Layout(stage="middle"))),
        feet=proxies(feet()),
    )
    return dict(
        records=records,
        omni=omni(records),
        single=single,
        feedback=feedback,
        tracking=read("tracking/audit.json"),
        timing=read("tracking/benchmark.json"),
        edits=edit,
        retarget=read("retarget/audit.json"),
        shells=shells,
        carriers=CARRIERS,
        axes=list(AXES),
        limits=RANGE_DEG.tolist(),
        orbit=table("orbit/stops.csv"),
        release=table("release/summary.csv"),
        recovery=table("release/handover/summary.csv"),
        boost=table("boost/summary.csv"),
        mass=table("sensitivity/mass.csv"),
        retime=table("sensitivity/retime.csv"),
        verify=read("verification.json"),
        trim=table("propulsion/turn.csv"),
        mobility=table("mobility/summary.csv"),
    )


def bundle(path, data):
    content = json.dumps(
        data, ensure_ascii=False, default=serial, allow_nan=False, separators=(",", ":")
    ).replace("<", "\\u003c")
    html = (
        (VIEW / "index.html")
        .read_text()
        .replace("%%STYLES%%", (VIEW / "style.css").read_text())
        .replace("%%MOTION%%", (VIEW / "motion.min.js").read_text())
        .replace("%%DRAW%%", (VIEW / "draw.js").read_text())
        .replace(
            "%%APP%%",
            (VIEW / "course.js").read_text()
            + "\n"
            + (VIEW / "switch.js").read_text()
            + "\n"
            + (VIEW / "feedback.js").read_text()
            + "\n"
            + (VIEW / "omni.js").read_text()
            + "\n"
            + (VIEW / "app.js").read_text(),
        )
        .replace("%%DATA%%", content)
    )
    path.write_text(html, encoding="utf8")
    print(path, round(path.stat().st_size / 1e6, 2), "MB")


def custom(path, extra, mode="turn"):
    # Embed the new trajectories into the same offline lab for comparison.
    base = DEST / "index.html"
    if base.is_file():
        data = json.loads(
            base.read_text()
            .split('<script type="application/json" id="archive">', 1)[1]
            .split("</script>", 1)[0]
        )
    else:
        data = dataset()
    data["custom"] = list(extra)
    data["customMode"] = mode
    data["records"].update(extra)
    bundle(path, data)


if __name__ == "__main__":
    bundle(DEST / "index.html", dataset())
