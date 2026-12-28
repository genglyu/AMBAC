"""Prepare compact, self-contained 3D illustrations for the HTML study."""

import base64
import json
import subprocess
import tempfile
import zlib
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FORMS = ROOT / "results/twin/mobility/morphologies"
KEYS = ("ball", "zeong", "oggo")
FITTED = ("rx78", "zaku", *KEYS, "oggo_deployed")
PROFILES = FORMS.parents[1] / "profiles"


def sources():
    for key in KEYS:
        if key != "oggo":
            yield key, "depart", "准备姿势", f"departures/{key}_ready"
            yield key, "depart", "屈肘前收", f"departures/{key}_fold"
        else:
            for angle in (90, 0, 45, 120, 135, 150, 160):
                yield key, "depart", f"双鼓同向 {angle}°", f"departures/oggo_{angle:03}"
        for mode, suffix in (("combined", "8_30"), ("yaw", "13_90"), ("small", "08_100_100")):
            for strategy, label in (("ambac", "纯关节"), ("rcs", "锁臂喷口")):
                source = (
                    f"turns/{key}_{strategy}_{suffix}_6"
                    if mode == "small"
                    else f"turns/large/{key}_{suffix}_{strategy}_6"
                )
                yield key, mode, label, source
        for variant, label in (
            ("fuel", "全关节省剂"),
            ("balanced", "综合代价"),
            ("locked", "锁臂"),
            ("elbows_fixed", "锁肘"),
        ):
            yield key, "hybrid", label, f"hybrid/{key}_{variant}"
    for angle in (0, 15, 30, 45, 60, 75, 90):
        label = f"转鼓反向 ±{angle}°" if angle else "转鼓中立"
        yield "oggo", "roll", label, f"roll/roll_90_{angle}"


def profile_sources():
    paths = dict(
        direct="单程", bounded="限幅单程", closed="闭环复位", loop_tail="回环接单程", locked="锁臂喷口"
    )
    rows = json.loads((PROFILES / "turns/rows.json").read_text())
    for row in rows:
        if row["resolution"] != 6 or not row["passed"]:
            continue
        values = ["＋" if x > 0 else "−" if x < 0 else "0" for x in row["axis"]]
        axis = " ".join(str(v) + str(k) if v != "0" else "0" for v, k in zip(values, "XYZ", strict=True))
        text = f"{row['index'] + 1:02}  {axis}  ·  {paths[row['path']]}"
        yield row["key"], row["mode"], text, "turns/records/" + row["id"]

    labels = dict(closed="闭环复位", open="自由终姿", rcs="锁臂喷口")
    for row in json.loads((PROFILES / "attitude/summary.json").read_text())["rows"]:
        text = row["label"] + " · " + labels[row["mode"]]
        yield row["key"], "slew", text, "attitude/records/" + row["id"]

    for name, label in (
        ("rx78", "背包与足底"),
        ("zaku", "背包与小腿"),
        ("ball", "垂直背喷"),
        ("ball_slanted", "斜置背喷"),
        ("zeong", "裙底七喷口"),
        ("oggo", "收臂"),
        ("oggo_deployed", "展臂"),
    ):
        yield "ball" if name == "ball_slanted" else name, "depart", label, "departures/" + name


def sample(key, mode, label, path, rig, *, folder=FORMS):
    # One sample per valve interval. The very short 1° examples need more.
    with np.load(folder / (path + ".npz")) as z:
        dt = {"small": 0.005, "rcs": 0.01, "ambac": 0.01}.get(mode, 0.04)
        step = round(dt / z["t"][1])
        if step < 1 or abs(dt - step * z["t"][1]) > 1.0e-8 or (len(z["t"]) - 1) % step:
            raise ValueError("Playback clock " + path)
        sel = slice(None, None, step)
        q = z["qpos"][sel]
        com = z["com"][sel]
        ints = z["integrals"][sel]
        levels = z["u"][sel]
        budget = rig["budgets"]
        v = budget["g0"] * budget["isp_s"]
        ports = rig["ports"]
        n_main = sum(a["group"] != "rcs" for a in ports)
        if not all(p["group"] != "rcs" for p in ports[:n_main]):
            raise ValueError("Expected mains first")
        if len(ports) != levels.shape[-1] or np.max(np.abs(levels[-1])) > 0:
            raise ValueError("Mismatched hardware")
        gimbal = z["gimbal"][sel].reshape(len(q), 3 * n_main) if "gimbal" in z else np.empty((len(q), 0))
        data = np.column_stack(
            [
                q[:, 3:],
                q[:, :3] - com,
                z["velocity"][sel],
                np.rad2deg(np.linalg.norm(z["qvel"][sel, 3:6], axis=1)),
                ints[:, 9] / v,
                ints[:, 7] * 0.001,
                com,
                levels,
                gimbal,
            ]
        )
        if not np.isfinite(data).all():
            raise ValueError("Invalid recording")
        # Byte shuffle keeps the static columns and the sparse valve data cheap.
        raw = np.ascontiguousarray(data.T, dtype="<f4").view("u1").reshape(-1, 4).T.tobytes()
        return dict(
            id=Path(path).stem,
            key=key,
            mode=mode,
            label=label,
            dt=dt,
            n=len(q),
            stride=data.shape[1],
            gimbal=bool(gimbal.size),
            data=base64.b64encode(zlib.compress(raw, 6)).decode("ascii"),
        )


def player(profiles=False):
    root = PROFILES if profiles else FORMS
    folder = root
    rigs = {}
    for key in FITTED if profiles else KEYS:
        parent = root / "variants" if key == "oggo_deployed" else root
        rigs[key] = json.loads((parent / key / "rig.json").read_text())
    rows = profile_sources() if profiles else sources()
    cases = [sample(k, m, text, name, rigs[k], folder=folder) for k, m, text, name in rows]
    if profiles:
        entries = json.loads((PROFILES / "attitude/summary.json").read_text())["rows"]
        targets = {r["id"]: r["target_wxyz"] for r in entries}
        for item in cases:
            if item["mode"] == "slew":
                item["target"] = targets[item["id"]]
    with tempfile.TemporaryDirectory() as dst:
        source = Path(dst) / "data.json"
        target = Path(dst) / "fragment.html"
        source.write_text(
            json.dumps(dict(rigs=rigs, cases=cases), ensure_ascii=False, separators=(",", ":"))
        )
        subprocess.run(
            ["node", str(ROOT / "viewer/twin/build.mjs"), str(source), str(target), "form_player"],
            cwd=ROOT,
            check=True,
        )
        fragment = target.read_text(encoding="utf-8")
        return (
            fragment.replace('id="formPlayer"', 'id="formPlayer" data-profiles="yes"', 1)
            if profiles
            else fragment
        )
