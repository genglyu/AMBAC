"""Compact transfer matrix and kinematic samples from the pre-existing studies."""

import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.control.gate import file_digest
from scripts.conference.media import OUT, ROOT, pack, read

STUDY = ROOT / "results/twin/profiles/ms/ambac"
SPACE = ROOT / "results/motion/space"
ROUTES = ("turn", "axial", "barrel", "scissors-a", "scissors-b")


def transfer(out):
    rows = []
    sources = {}
    keys = None
    for label, name, roles in (
        ("regular", "summary.csv", ("resolved",)),
        ("guarded", "guarded_summary.csv", ("legacy", "ports", "replay", "resolved")),
    ):
        p = STUDY / name
        sources[label] = file_digest(p)
        with p.open() as f:
            t = list(csv.DictReader(f))
        for role in roles:
            sub = [v for v in t if v["mode"] == role]
            labels = {(v["family"], v["index"], v["angle_deg"], v["axis"]) for v in sub}
            if len(labels) != 135 or len(sub) != 135 or keys is not None and labels != keys:
                raise ValueError("Targets changed between transfer stages")
            keys = labels
            for v in sub:
                rows.append(
                    dict(
                        key=v["family"],
                        direction=int(v["index"]),
                        angle=int(v["angle_deg"]),
                        method=role if label == "guarded" else "ordinary",
                        ok=v["passed"] == "True",
                        reason=v["reason"],
                        time_s=float(v["time_s"]) if v["time_s"] else None,
                        error_deg=float(v["error_deg"]) if v["error_deg"] else None,
                    )
                )
    pack(out / "data/transfer.json", dict(reports=sources, results=rows))


def routes(out):
    summary = read(SPACE / "summary.json")
    records = {}
    traces = {}
    for key in ROUTES:
        fn = SPACE / (key + ".json")
        z = read(fn)
        t = np.asarray(z["t"])
        q = np.asarray(z["q"])
        if q.shape != (len(t), 27) or len(z["com"]) != len(t) or len(z["v"]) != len(t):
            raise ValueError("Unexpected body rig")
        np.testing.assert_allclose(np.diff(t), 0.02, atol=1e-7)
        np.testing.assert_allclose(np.linalg.norm(q[:, 3:7], axis=1), 1.0, atol=2e-7)
        if key == "turn":
            np.testing.assert_allclose(z["com"], np.outer(t, [30, 0, 0]), atol=2e-6)
            turn = Rotation.from_quat(q[[0, -1], 3:7], scalar_first=True)
            np.testing.assert_allclose((turn[0].inv() * turn[1]).magnitude(), np.pi, atol=1e-6)
        elif np.asarray(z["power"]).shape != (len(t), 6):
            raise ValueError("Expected the two main units and four sole valves")
        if key in ("axial", "barrel"):
            take = (t >= 8) & (t <= 24)
            radius = np.linalg.norm(np.asarray(z["com"])[take, 1:], axis=1)
            np.testing.assert_allclose(radius, 32 if key == "barrel" else 0, atol=5e-5)
        traces[key] = np.array(z["com"])
        replay = out / "replay" / ("route-" + key + ".json")
        pack(replay, z)
        records[key] = dict(source=file_digest(fn), replay=file_digest(replay))
    rel = traces["scissors-a"] - traces["scissors-b"]
    np.testing.assert_allclose(abs(rel[:, 2]), 28, atol=1e-5)
    if np.min(np.linalg.norm(rel, axis=1)) < 48.82:
        raise ValueError("Inconsistent formation")
    pack(
        out / "data" / "routes.json",
        dict(reports=summary, traces=records, source=file_digest(SPACE / "summary.json")),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=OUT)
    args = p.parse_args()
    transfer(args.output)
    routes(args.output)


if __name__ == "__main__":
    main()
