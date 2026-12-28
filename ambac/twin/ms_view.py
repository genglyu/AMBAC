"""Build the numerical viewer or preload local models from the supplied files."""

import argparse
import base64
import gzip
import hashlib
import json
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from . import ROOT
from .common import D2R, G0, ISP
from .condition import assemble
from .design_data import ORDER
from .ms_inputs import SHIELD_HASH, SHIELD_MEMBER, TREE_ID, WEAPONS_TREE, fingerprint, models_at
from .ms_model import CANT_DEG, FOLDER, measurements
from .ms_module import CAP
from .ms_playback import revised
from .ms_release import components
from .ms_trials import read

VIEWER = ROOT / "viewer" / "twin" / "ms"


def tidy(x, places=5):
    return np.asarray(x).round(places).tolist()


def series(k, mode):
    powered = mode == "free_lr_power"
    if mode == "exit":
        filename = FOLDER / "departures" / (k + ".npz")
        meta = read(filename.with_suffix(".json"))
        row = meta["primary"]
        end = row["total_s"]
        ids = row["gimbal"]["ids"]
        summary = dict(
            time=end,
            work=row["work_kJ"],
            fuel=row["fuel_kg"],
            peak=row["speed_m_s"],
            radius=row["exit_course"]["min_radius_m"],
            final=row["exit_course"]["final_speed_m_s"],
            bank=row["stages"][-1]["bank_deg"],
        )
    elif mode == "shape":
        folder = FOLDER / "ambac" / "guarded"
        filename = folder / (k + "_30_08_resolved.npz")
        row = read(folder / (k + "_30_08.json"))[-1]
        end = row["time_s"]
        ids = []
        summary = dict(
            time=end,
            work=row["work_kJ"],
            fuel=row["fuel_kg"],
            margin=row["margin"],
            repeats=row.get("repeats", 1),
        )
    elif mode.startswith("free_"):
        task = mode.split("_")[1]
        folder = FOLDER / ("module/coordinated_lr" if powered else "separation/brace_" + task)
        filename = folder / "combined.npz"
        row = read(folder / ("carrier.json" if powered else "feedback.json"))
        event = read(folder / "release.json")
        if powered:
            case = read(folder / "result.json")
            assert case["stopped"]
            trace = case["primary"]
            end = case["end_s"]
        else:
            trace = read(folder / "status.json")
            assert trace["clear"] and trace["half_clear"]
            end = row["cutoff_s"] + event["dwell_s"]
        ids = []
        summary = dict(
            time=end,
            work=row["work_kJ"],
            fuel=row["fuel_kg"],
            remaining=event["after_kg"],
            delta_mass=event["removed_kg"],
            unlock=event["dwell_s"],
            out=max(trace["clear_time_s"].values()),
            minGap=trace["min_gap_m"],
            kick=event["impulse_each_Ns"],
            carried_H=float(np.linalg.norm(event["carrier_H_Nms"])),
        )
        if powered:
            summary.update(
                start=case["begin_s"],
                brake=case["brake_s"],
                interval=case["duration_s"],
                cap=CAP,
                open=max(v["first_four_s"] for v in trace["units"].values()),
                carrierTime=trace["carrier_cutoff_s"],
            )
    else:
        folder = FOLDER / "contacts" / (k + "_ms_arm_28") / "recovery"
        filename = folder / "flight.npz"
        row = read(folder / "feedback.json")
        end = row["cutoff_s"]
        ids = []
        summary = dict(
            time=end,
            work=row["work_kJ"],
            fuel=row["fuel_kg"],
            impulse=row["contact"]["normal_Ns"],
            pair=[row["contact"]["episodes"][0][x] for x in ["link1", "link2"]],
        )
    with np.load(filename) as z:
        t = z["t"]
        step = max(
            1,
            round(
                (0.04 if mode == "exit" else 0.02 if mode == "impact" else max(0.01, end / 550))
                / (t[1] - t[0])
            ),
        )
        # Sample the powered experiment on its valve clock and include
        # every switch, the measured first-clear time and socket travel.
        if powered:
            step = 4
        ix = np.unique(
            np.r_[
                np.arange(0, len(t), step),
                np.argmin(abs(t - end)),
                len(t) - 1,
                np.arange(10) if mode == "impact" else np.array([], int),
                np.arange(0, 101) if mode.startswith("free_") else np.array([], int),
                np.argmin(abs(t - summary["open"])) if powered else np.array([], int),
            ]
        )
        frames = dict(
            summary=summary,
            ids=ids,
            t=tidy(t[ix], 4),
            base=tidy(z["qpos"][ix, 3:7], 7),
            q=tidy(z["qpos"][ix, 7:], 6),
            pos=tidy(z["com"][ix] if "com" in z else z["qpos"][ix, :3], 4),
            spin=tidy(np.linalg.norm(z["qvel"][ix, 3:6], axis=1) / D2R, 4),
        )
        if "velocity" in z:
            frames.update(
                speed=tidy(np.linalg.norm(z["velocity"][ix], axis=1), 4),
                fuel=tidy(z["integrals"][ix, 9] / (G0 * ISP), 4),
                u=tidy(z["u"][ix] * 0.001, 4),
            )
        if "gimbal" in z:
            frames["gimbal"] = tidy(z["gimbal"][ix], 6)
        if "contact_Ns" in z:
            frames["impulse"] = tidy(z["contact_Ns"][ix], 4)
        if mode.startswith("free_"):
            kept = row["port_names"]
            plant = assemble("zeong_ms").plant
            names = [jet.name for jet in plant.ports]
            u = np.zeros((len(ix), len(names)))
            u[:, [names.index(name) for name in kept]] = z["u"][ix]
            frames["u"] = tidy(u * 0.001, 4)
            expense = np.r_[0.0, np.cumsum(z["u"].sum(1)[:-1])] * (t[1] - t[0]) / (G0 * ISP)
            np.testing.assert_allclose(expense[-1], row["fuel_kg"], atol=1.0e-6)
            frames["fuel"] = tidy(expense[ix], 5)
            frames["pods"] = {}
            if powered:
                frames["motors"] = {}
            root = z["qpos"][ix, :7]
            inv = Rotation.from_quat(root[:, 3:], scalar_first=True).inv()
            for side in task:
                pod = z["pod_" + side][ix]
                local = inv * Rotation.from_quat(pod[:, 3:], scalar_first=True)
                centre = np.array(components(plant, side)[0]["com"])
                position = inv.apply(pod[:, :3] - root[:, :3]) - local.apply(centre)
                frames["pods"][side] = tidy(np.column_stack([position, local.as_quat()]), 8)
                if powered:
                    jets = event["units"][side]["port_names"]
                    levels = z["forces_" + side]
                    u[:, [names.index(jet) for jet in jets]] = levels[ix]
                    cost = np.r_[0.0, np.cumsum(levels.sum(axis=1)[:-1])] * (t[1] - t[0]) / (G0 * ISP)
                    np.testing.assert_allclose(cost[-1], trace["units"][side]["fuel_kg"], atol=1.0e-6)
                    rates = z["vel_" + side][ix]
                    frames["motors"][side] = dict(
                        speed=tidy(np.linalg.norm(rates[:, :3], axis=1), 5),
                        spin=tidy(np.linalg.norm(rates[:, 3:], axis=1) / D2R, 6),
                        fuel=tidy(cost[ix], 5),
                        blocked={
                            name: col.tolist()
                            for name, col in zip(jets, z["masked_" + side][ix].T, strict=True)
                        },
                    )
            frames["u"] = tidy(u * 0.001, 4)
            frames["gap"] = tidy(np.min([z["gap_" + s][ix] for s in task], axis=0), 6)
    return frames


def export():
    dataset = dict(
        hash=measurements()["sha256"], archives=list(measurements()["source_archives"]), craft={}
    )
    if (FOLDER / "mount.json").exists():
        dataset["mounted"] = read(FOLDER / "mount.json")["sha256"]
    env = FOLDER / "envelope"
    with np.load(env / "grid.npz") as z:
        dataset.update(direction=tidy(z["direction"], 6), faces=z["triangles"].tolist())
    fields = read(env / "summary.json")
    new_fields = FOLDER / "trim" / "authority"
    with np.load(new_fields / "grid.npz") as grid:
        np.testing.assert_allclose(grid["direction"], dataset["direction"], atol=1.0e-6)
    revisions = read(new_fields / "summary.json")
    skin = read(FOLDER / "skin.json")
    for k in ORDER:
        c = assemble(k + "_ms")
        base = measurements()["models"][k]
        dat = dict(
            model=base["model"],
            hash=base["sha256"],
            member=base["member"],
            scale=base["scale"],
            origin=base["origin_glb_m"],
            mounts=base["mounts"],
            armour=base.get("armour", {}),
            latest=revised(k, base),
            mass=c.plant.gross,
            force=c.plant.thrust,
            joints=c.spec["joints"],
            boxes={n: b["boxes"] for n, b in c.spec["links"].items() if b["boxes"]},
            ports=c.spec["ports"],
            marks=c.spec["registration"],
            pose=c.q.tolist(),
            pivots={n: v["bone"] for n, v in base["pivots"].items()},
            cant=CANT_DEG.get(k, 0),
            series={m: series(k, m) for m in ("exit", "shape", "impact")},
            fields={},
            blocked={},
        )
        rings = {r["name"]: r for r in base["rings"]}
        dat["marks"] = [dict(m) for m in dat["marks"]]
        for mark in dat["marks"]:
            if "samples" not in mark:
                mark["samples"] = rings[mark.get("candidate", mark["name"])]["samples"]
        for pose, q in (("datum", c.q * 0), ("ready", c.q)):
            for prepared in [False, True] if k in CANT_DEG else [False]:
                plant = assemble(k + "_ms_cant") if prepared else c
                report = plant.audit(q, plant.vehicle("native").usable)
                hits = {
                    r["port"]: r["links"]
                    for r in skin
                    if r["key"] == k
                    and r["pose"] == pose
                    and r["mesh_hit"]
                    and r["cant_deg"]
                    == (dat["cant"] if prepared and r["port"].startswith("main_") else 0)
                }
                dat["blocked"][pose + ("_cant" if prepared else "")] = dict(
                    hits=list(report["plume"]), skin=hits
                )
        if k == "zeong":
            for name in ("free_l", "free_r", "free_lr", "free_lr_power"):
                dat["series"][name] = series(k, name)
        if k in CANT_DEG:
            dat["aimed"] = assemble(k + "_ms_cant").spec["ports"]
        for row in sorted(revisions, key=lambda v: v["mode"] != "swing"):
            if row["vehicle"] != k:
                continue
            with np.load(new_fields / (row["id"] + ".npz")) as z:
                dat["fields"][row["mode"]] = dict(
                    values=tidy(z["a"], 6),
                    lo=row["min_m_s2"],
                    hi=row["max_m_s2"],
                    mean=row["mean_m_s2"],
                    count=row["nonzero"],
                    delay=row["lead_s"],
                )
        for row in fields:
            if row["key"] != k or row["name"].endswith("_ms_turn"):
                continue
            with np.load(env / "solutions" / (row["name"] + ".npz")) as z:
                dat["fields"][row["name"][len(k) :] or "old"] = dict(
                    values=tidy(z["accelerations"], 5),
                    lo=row["min_m_s2"],
                    hi=row["max_m_s2"],
                    mean=row["mean_m_s2"],
                )
        dataset["craft"][k] = dat
    return dataset


def private_copy(archive):
    """Never put source meshes or the private HTML in the numerical export."""
    directory = ROOT / ".local-study" / "registered"
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    target = directory / "index.html"
    before, after = (FOLDER / "index.html").read_bytes().split(b"<!-- LOCAL_MODELS -->")
    if fingerprint(archive) not in {*measurements()["source_archives"], TREE_ID, WEAPONS_TREE}:
        raise ValueError("Expected the surveyed model folder or ZIP")
    with models_at(archive) as z, TemporaryDirectory(dir=directory) as tmp:
        path = Path(tmp) / target.name
        with path.open("wb") as f:
            f.write(before)
            for key, model in measurements()["models"].items():
                buf = z.read(model["member"])
                if hashlib.sha256(buf).hexdigest() != model["sha256"]:
                    raise ValueError(key)
                f.write(f'<script type="application/octet-stream" id="local-{key}">'.encode())
                f.write(base64.b64encode(buf))
                f.write(b"</script>\n")
            for key in ("rx78", "zaku"):
                reg = read(FOLDER / "gear" / key / "registration.json")
                if reg["member"] not in z.namelist():
                    continue
                buf = z.read(reg["member"])
                if hashlib.sha256(buf).hexdigest() != reg["sha256"]:
                    raise ValueError("Mismatched gear file for " + key)
                f.write(f'<script type="application/octet-stream" id="local-gear-{key}">'.encode())
                f.write(base64.b64encode(buf))
                f.write(b"</script>\n")
            if SHIELD_MEMBER in z.namelist():
                buf = z.read(SHIELD_MEMBER)
                if hashlib.sha256(buf).hexdigest() != SHIELD_HASH:
                    raise ValueError("Shield does not match the measured mounting")
                f.write(b'<script type="application/octet-stream" id="local-shield-rx78">')
                f.write(base64.b64encode(buf))
                f.write(b"</script>\n")
            f.write(after)
        path.chmod(0o600)
        path.replace(target)
    print("Private model viewer:", target)


def encode_path(points):
    """Use third differences in integer nanometres for smooth recorded paths.

    Each intermediate sum is an exact JS integer. Preserve every digit
    exported by the playback sampler instead of quantizing the paths again.
    """
    raw = np.asarray(points)
    fixed = np.rint(raw * 1e9).astype(np.int64)
    if abs(fixed).max() >= 2**49 or not np.array_equal(fixed / 1e9, raw):
        raise ValueError("Path precision would change")
    for _ in range(3):
        fixed = np.diff(fixed, axis=0, prepend=0)
    return fixed.tolist()


def encode_wire_frames(data):
    """Lossless fixed-point deltas of the rounded playback nozzle arrays."""
    latest = data["craft"]["zeong"]["latest"]
    for group in ("tether", "turn"):
        for track in latest[group].values():
            for field in ("u", "lip", "gimbal"):
                raw = np.asarray(track[field])
                absolute = np.rint(raw * 100_000_000).astype(np.int64)
                if np.max(np.abs(absolute)) >= 2**52 or not np.array_equal(absolute / 100_000_000, raw):
                    raise ValueError("Nozzle precision would change")
                matrix = absolute.reshape(len(raw), -1)
                track[field] = np.diff(matrix, axis=0, prepend=0).tolist()
            for side, points in track.get("pods", {}).items():
                track["pods"][side] = encode_path(points)
            for line in track.get("lines", {}).values():
                for field in ("start", "end"):
                    line[field] = encode_path(line[field])
            if "tracks" in track:
                track["tracks"] = [encode_path(points) for points in track["tracks"]]
    rx = data["craft"].get("rx78", {}).get("latest", {})
    for track in (*rx.get("rush", {}).values(), *rx.get("retimed", {}).values()):
        for key in ("q", "base", "world", "plate"):
            track[key] = encode_path(track[key])
        track["tracks"] = [encode_path(points) for points in track["tracks"]]
    for item in rx.get("armed", {}).values():
        for track in item.values():
            for key in ("q", "base", "world", "plate"):
                track[key] = encode_path(track[key])
    return data


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--local",
        type=Path,
        metavar="SOURCE",
        help="Also create a private ready-to-open page with the five local models",
    )
    p.add_argument(
        "--preload-only",
        action="store_true",
        help="Use the existing numerical viewer and the unpacked models from the checkout",
    )
    a = p.parse_args()
    if a.preload_only:
        from .ms_inputs import UNPACKED

        private_copy(a.local or UNPACKED)
        return
    content = json.dumps(
        encode_wire_frames(export()), ensure_ascii=False, separators=(",", ":"), allow_nan=False
    ).encode()
    with TemporaryDirectory() as tmp:
        payload = Path(tmp) / "measurements.txt"
        payload.write_bytes(base64.b64encode(gzip.compress(content, compresslevel=7, mtime=0)))
        subprocess.run(
            ["node", str(VIEWER / "build.mjs"), str(payload), str(FOLDER / "index.html")],
            cwd=ROOT,
            check=True,
        )
    if a.local:
        private_copy(a.local)


if __name__ == "__main__":
    main()
