"""Trace the boundary between internal contact and a specified external impulse."""

import argparse
import csv
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import file_digest
from scripts.conference.media import FILM, OUT, ROOT, pack, read
from scripts.documentary.pack import arr, clip

MS = ROOT / "results/twin/profiles/ms"


def table(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def spin(out):
    path = ROOT / "results/spatial/spin.csv"
    entries = table(path)
    values = {}
    for k, name in enumerate(["spin_off", "spin_on"]):
        z = read(FILM / "replay" / f"mech-{name}.json")
        r = entries[k]
        if (r["accepted"] == "True") != bool(k):
            raise ValueError("Unexpected outcome")
        h = np.linalg.norm(z["H"], axis=1)
        np.testing.assert_allclose(
            [h[0] * 1e3, h[-1] * 1e3, z["err"][-1], z["speed"][-1]],
            [
                float(r[key])
                for key in ("initial_H_Nms", "final_H_Nms", "attitude_error_deg", "final_omega_deg_s")
            ],
            atol=0.003,
            rtol=0,
        )
        values[name] = {
            a: float(b)
            for a, b in r.items()
            if a not in ("name", "fixed_axes", "accepted", "jets_enabled")
        }
    pack(out / "data/spin.json", dict(values=values, source=file_digest(path)))


def changes(out):
    fn = MS / "events/summary.csv"
    entries = table(fn)
    if len(entries) != 22 or any(r["passed"] != "True" for r in entries):
        raise ValueError("Check the successful set and the speed exceptions")
    p = MS / "events/zeong_ms_hit"
    f = read(p / "feedback.json")
    finer = read(p / "refined.json")
    rig = read(MS / "plants/zeong_ms/rig.json")
    if (
        not f["passed"]
        or not finer["passed"]
        or f["joint_names"] != [q["name"] for q in rig["joints"]]
        or f["port_names"] != [q["name"] for q in rig["ports"]]
        or f["joint_names"] != [q["name"] for q in read(FILM / "replay/zeong.json")["joints"]]
    ):
        raise ValueError("Unaligned impulse recording")
    incident = read(p / "change.json")["impulse"]
    with np.load(p / "flight.npz", allow_pickle=False) as z:
        B = z["H"]
        v = z["velocity"]
        u = z["integrals"]
        np.testing.assert_allclose(f["mass_kg"] * v[0], incident["linear_Ns"], atol=0.001)
        np.testing.assert_allclose(B - B[0], u[:, 3:6], atol=0.001)
        np.testing.assert_allclose(f["mass_kg"] * (v - v[0]), u[:, :3], atol=0.001)
        np.testing.assert_allclose(z["t"][-1], f["cutoff_s"] + f["coast_s"], atol=1e-7)
        meta = dict(
            time=f["cutoff_s"],
            step_s=f["step_s"],
            impulse=incident,
            source=file_digest(p / "flight.npz"),
            hold_error=f["target_error_deg"],
            fine_hold_error=finer["target_error_deg"],
        )
        film = clip(z, meta, index=np.arange(len(z["t"])))
        film.update(
            error=arr(z["error"], 9),
            H=arr(B),
            velocity=arr(v, 9),
            impulse=arr(z["contact_Ns"] / 1000),
            ports=rig["ports"],
            fuel=arr(u[:, 9] / (9.80665 * 2000)),
        )
        np.testing.assert_allclose(film["fuel"][-1], f["fuel_kg"] * 0.11, atol=1e-4)
        pack(out / "replay/observed-impact.json", film)
    sources = {}
    for topic in ("events", "contacts", "contacts/ambac"):
        path = MS / topic / "summary.csv"
        sources[topic] = dict(sha256=file_digest(path), rows=table(path))
    pack(out / "data/incidents.json", sources)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=OUT)
    out = p.parse_args().output
    spin(out)
    changes(out)


if __name__ == "__main__":
    main()
