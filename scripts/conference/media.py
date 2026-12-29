"""Extract measured flight states for paper figures and film. No pose solving here."""

import argparse
import json
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from scripts.documentary.pack import arr, clip

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "results/conference"
WORK = ROOT / ".local-study/siggraph"
FILM = ROOT / "results/film"


def read(p):
    return json.loads(p.read_text())


def pack(p, data):
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(data, separators=(",", ":"), ensure_ascii=False, allow_nan=False) + "\n")


def export(path, identity, length, vehicle, *, expected=None):
    # Valves are held for each 40 ms. Retain a sample at all such boundaries,
    # with finer samples for fast unpowered strokes and slow-motion closeups.
    with np.load(path, allow_pickle=False) as z:
        t = z["t"]
        n = int(round(0.01 / t[1]))
        if n < 1 or abs(t[-1] - length - 2) > 1e-6 or abs(t[n] - 0.01) > 1e-8:
            raise ValueError("Unexpected flight clock")
        if expected and file_digest(path) != expected:
            raise ValueError("Unexpected trace")
        meta = read(FILM / f"replay/{vehicle}.json")
        if "names" in z and list(z["names"]) != [p["name"] for p in meta["latest"]["ports"]]:
            raise ValueError("Unmatched port order")
        caps = np.array([j["effort_Nm"] for j in meta["joints"]])
        if "motor_caps" in z:
            np.testing.assert_allclose(z["motor_caps"], caps)
        if z["u"].shape[1] != len(meta["latest"]["ports"]):
            raise ValueError("Unexpected valve count")
        stride = max(n // 4, 1) if length < 1.5 else n if length < 7 else n * 2 if length < 21 else n * 4
        if len(t) % stride != (1 % stride):
            raise ValueError("Loss of coast endpoint")
        idx = np.arange(0, len(t), stride)
        info = dict(id=identity, time=length, vehicle=vehicle)
        x = clip(z, info, index=idx)
        x["load"] = arr(np.max(abs(z["tau"][idx]) / caps, axis=1), 5)
        x["power"] = arr(np.maximum(z["tau"][idx] * z["qvel"][idx, 6:], 0).sum(1) / 1000, 4)
        x["H"] = arr(z["H"][idx])
        if not z["u"].any():
            del x["u"]
        if max(x["error"][int(round(length / t[stride])) :]) > 0.001:
            raise ValueError("Unverified target")
    return x


def flights(dest, maneuvers, powered=None, timing=None):
    meta = read(maneuvers / "maneuvers.json")
    for key in ORDER:
        shots = {}
        for kind, row in meta["vehicles"][key]["trials"].items():
            if kind != "rated" and key not in ("rx78", "zaku"):
                continue
            shots[kind] = export(
                maneuvers / key / kind / "flight.npz",
                kind,
                row["nominal"]["time_s"],
                key,
                expected=row["record"],
            )
        if powered:
            trials = read(powered / "powered.json")["trials"]
            for name, hybrid in (("assist", True), ("jets", False)):
                matches = [r for r in trials if r["vehicle"] == key and bool(r["gain"]) == hybrid]
                row = min(matches, key=lambda x: x["refined"]["time_s"])
                v = row["refined"]
                shots[name] = export(
                    powered / (v["id"] + ".npz"), name, v["time_s"], key, expected=row["record"]
                )
        if timing:
            tests = read(timing / (key + ".json"))
            for method in ("published", "uniform"):
                r = tests[method]["own"]
                shots[method] = export(
                    timing / f"{key}-{method}-own.npz",
                    method,
                    r["attempted_s"],
                    key,
                    expected=r["trace"],
                )
        pack(dest / f"{key}.json", shots)
        print(key, {k: len(v["t"]) for k, v in shots.items()})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=OUT / "replay")
    p.add_argument("--maneuvers", type=Path, required=True)
    p.add_argument("--powered", type=Path)
    p.add_argument("--timing", type=Path)
    a = p.parse_args()
    flights(a.output, a.maneuvers, a.powered, a.timing)


if __name__ == "__main__":
    main()
