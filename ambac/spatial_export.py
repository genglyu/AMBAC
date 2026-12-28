"""Data interchange for the attitude planner, notebook and standalone viewer."""

import base64
import gzip
import json
import warnings
from dataclasses import asdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from .experiment import RESULTS, save_csv
from .spatial import rotation

DEST = RESULTS / "spatial"
NAMES = {"jets": "仅喷口", "hybrid": "肢体与喷口", "ambac": "纯肢体", "idle": "保持姿态"}


def angles(r):
    with warnings.catch_warnings():
        # A gimbal lock only affects these human-readable labels.
        warnings.simplefilter("ignore", UserWarning)
        return r.as_euler("ZYX", degrees=True).round(6).tolist()


def orientation(values):
    a = np.asarray(values, dtype=float)
    if not np.isfinite(a).all():
        raise ValueError("姿态参数必须为有限数值")
    if a.shape == (3,):
        return Rot.from_euler("ZYX", a, degrees=True)
    if a.shape == (4,) and np.linalg.norm(a) > 1.0e-10:
        return rotation(a)
    raise ValueError("请输入三个角度或非零四元数 w x y z")


def replay(run, title=None, note=None, requested=None):
    a, p, s = run.data, run.plan, run.stats
    count = min(len(a["t"]) - 1, max(480, 240 * p.cycles))
    ix = np.rint(np.linspace(0, len(a["t"]) - 1, count + 1)).astype(int)
    start, goal = rotation(p.start), rotation(p.goal)
    axis = (goal * start.inv()).as_rotvec()
    axis = axis / np.linalg.norm(axis) if np.linalg.norm(axis) > 1.0e-12 else np.array([0.0, 0.0, 1.0])
    base = np.c_[
        a["error_deg"],
        a["speed_deg_s"],
        a["fuel"],
        a["power"] / 1000,
        a["integral"][:, 9] / 1000,
        a["H"] @ axis / 1000,
        a["H_trunk"] @ axis / 1000,
        a["joint_deg"][:, [2, 8]],
        a["drift"],
        a["tip_acc"] / 9.80665,
        np.abs(a["tau"]).max(axis=1) / 1000,
    ]
    bodies = np.concatenate([a["body_pos"][ix], a["body_quat"][ix]], axis=2)
    data = np.column_stack(
        [
            base[ix],
            a["com"][ix],
            bodies.reshape(len(ix), -1),
            a["jet_position"][ix],
            a["jet_force"][ix],
            a["omega_deg_s"][ix],
            a["joint_deg"][ix],
        ]
    )
    requested = list(requested) if requested is not None and len(requested) == 3 else angles(goal)
    if note is None:
        posture = "四肢已复位" if p.closed else "四肢在新的构型停稳"
        note = (
            f"{NAMES[s['mode']]}，{posture}。切断控制后自由漂浮 {s['hold_s']:g} 秒，"
            f"最大姿态误差 {s['hold_error_deg']:.2e}°。"
        )
    return dict(
        name=p.name,
        title=title or NAMES[s["mode"]],
        note=note,
        rig="spatial",
        target=0,
        targetEuler=requested,
        startEuler=angles(start),
        startQuat=list(p.start),
        goalQuat=list(p.goal),
        initialSpin=list(p.spin),
        axis=axis.tolist(),
        mount=p.mount,
        pitch=False,
        joint="spatial",
        stats=s,
        bodies=bodies.shape[1],
        pods=4,
        stride=data.shape[1],
        count=count,
        frames=np.round(data, 6).ravel().tolist(),
    )


def write_record(out, run, mission=None, *, rich=False):
    """Retain full precision for independent analysis and re-simulation."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    if rich:
        np.savez_compressed(out / "trace.npz", **run.data)
        if mission is not None:
            save_csv(
                out / "candidates.csv",
                [c.info() for c in sorted(mission.candidates, key=lambda x: x.cost)],
            )
            (out / "screening.json").write_text(
                json.dumps(mission.rejections, ensure_ascii=False, indent=2) + "\n"
            )
        a = run.data
        columns = np.c_[
            a["t"],
            a["qpos"][:, 3:7],
            a["error_deg"],
            a["omega_deg_s"],
            a["fuel"],
            a["integral"][:, 9],
            a["power"],
            a["joint_deg"],
            a["tau"],
        ]
        joints = [mission.conn.m.actuator(i).name for i in range(12)]
        header = [
            "t_s",
            "qw",
            "qx",
            "qy",
            "qz",
            "error_deg",
            "wx_deg_s",
            "wy_deg_s",
            "wz_deg_s",
            "propellant_kg",
            "positive_work_J",
            "positive_power_W",
            *[x + "_deg" for x in joints],
            *[x + "_Nm" for x in joints],
        ]
        np.savetxt(
            out / "trace.csv", columns, delimiter=",", header=",".join(header), comments="", fmt="%.12g"
        )
    else:
        (out / "traces").mkdir(exist_ok=True)
        keep = (
            "t",
            "qpos",
            "qvel",
            "tau",
            "com",
            "com_vel",
            "H",
            "H_trunk",
            "integral",
            "error_deg",
            "jet_force",
            "jet_position",
            "kinetic",
            "tip",
            "base_acc",
            "H_error",
            "P_error",
            "energy_error",
            "gimbal",
            "hold",
            "power",
        )
        np.savez_compressed(out / "traces" / f"{run.plan.name}.npz", **{k: run.data[k] for k in keep})
    record = dict(plan=asdict(run.plan), stats=run.stats)
    if mission is not None:
        record["options"] = asdict(mission.options)
    if rich:
        (out / "flight.json").write_text(
            json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        )
    return record


def standalone(item, out):
    """Reuse all bundled assets without invoking node or fetching a CDN."""
    src = (RESULTS.parent / "index.html").read_text()
    tag = '<script id="records" type="application/octet-stream">'
    before, rest = src.split(tag, 1)
    content, after = rest.split("</script>", 1)
    db = json.loads(gzip.decompress(base64.b64decode(content)))
    additions = item if isinstance(item, list) else [item]
    names = {c["name"] for c in additions}
    db["cases"] = additions + [c for c in db["cases"] if c["name"] not in names]
    raw = json.dumps(db, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode()
    encoded = base64.b64encode(gzip.compress(raw, compresslevel=6, mtime=0)).decode()
    # Local studies share navigation. Arbitrary user exports stay portable.
    if Path(out).resolve().parent in [RESULTS / k for k in ("feedback", "divert", "route")]:
        before = before.replace('href="results/', 'href="../../results/')
        before = before.replace('<a id="atlas"', '<a href="../../index.html">主实验</a><a id="atlas"')
    else:
        before = before.replace('<div id="studies" ', '<div hidden id="studies" ')
    Path(out).write_text(before + tag + encoded + "</script>" + after)
