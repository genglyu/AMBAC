"""Condense completed installed-flight checks. Keep trajectories and meshes local."""

import argparse
import hashlib
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_text())


def summarize(folder):
    models = read(folder / "installed.json")
    checks = read(folder / "installed-checks.json")
    mounts = read(folder / "mounts.json")
    exchange = read(folder / "exchange/audit.json")
    assert checks["version"] == models["version"] == "ambac.installation.2"
    assert checks["mujoco"] == models["mujoco"]
    fleet = models["vehicles"]
    assert set(fleet) == mounts.keys() == checks["drills"].keys() == checks["demos"].keys()
    assert len(exchange) == 24 and all(not x["collisions"] for x in exchange.values())
    keys = ("short", "cross", "demo", "lateral", "slow", "rolling")
    station = dict(
        dt_s=1 / 120,
        ticks=18000,
        terminal_hold_s=10,
        distance_m=0.25,
        speed_m_s=0.05,
        count=0,
        accepted=0,
        trials={},
    )
    survey = {}
    for key, src in fleet.items():
        batch = read(folder / "station" / (key + ".json"))
        assert batch["vehicle"] == key and batch["urdf"] == src["urdfHash"]
        assert (batch["dt_s"], batch["ticks"]) == (station["dt_s"], station["ticks"])
        assert [r["task"] for r in batch["tests"]] == list(keys)
        station["trials"][key] = {}
        for case in batch["tests"]:
            case.pop("trace_s_m_mps_dps")
            task = case.pop("task")
            assert case["accepted"] == (case["entry_s"] is not None)
            if case["accepted"]:
                assert 0 < case["entry_s"] <= 140 and case["last_m"] <= 0.25 and case["last_m_s"] <= 0.05
            station["trials"][key][task] = case
            station["count"] += 1
            station["accepted"] += int(case["accepted"])
        rows = mounts[key]
        ports = [x["name"] for x in src["ports"]]
        assert all(set(row["residual"]) == set(ports) for row in rows)
        survey[key] = dict(
            urdf=src["urdfHash"],
            skin=src["skinHash"],
            survey=src["survey"],
            ports=ports,
            poses=len(rows),
            vertices=sum(r["n"] for r in rows),
            firing_ports_sampled=sum(r["on"] for r in rows),
            max_marker_m=max(r["peak"] for r in rows),
            max_attachment_error_m=max(r["mount"] for r in rows),
        )
        if key == "zaku":
            survey[key]["shoulder_m"] = {r["phase"]: r["shoulder"] for r in rows if r["shoulder"]}
    return dict(
        calibration_sha256=hashlib.sha256((folder / "installed.json").read_bytes()).hexdigest(),
        checks=checks,
        render=survey,
        exchange=dict(frames=sum(x["frames"] for x in exchange.values()), segments=exchange),
        station=station,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    report = summarize(args.folder)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(report["exchange"]["frames"], report["station"]["accepted"], report["station"]["count"])
