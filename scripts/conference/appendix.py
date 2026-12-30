"""Validate legacy direction tables, package the sampled map and select jump poses."""

import argparse
import csv
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from ambac.twin.mobility import sphere, statistics
from scripts.conference.media import FILM, OUT, pack, read


def field(path):
    d, _, w = sphere(4)
    if len(d) != 2562 or not np.isclose(w.sum(), 1):
        raise ValueError("Unexpected direction grid")
    grid = path / "grid.npz"
    with np.load(grid) as f:
        np.testing.assert_allclose(f["direction"], d, rtol=0, atol=1e-12)
        np.testing.assert_allclose(f["weight"], w, rtol=0, atol=1e-14)
    data = {}
    with (path / "fields.csv").open() as f:
        for row in csv.DictReader(f):
            key = row["id"] + "_" + row["mode"]
            if key in data or int(row["samples"]) != len(d):
                raise ValueError("Missing field or repeated direction table")
            with np.load(path / (key + ".npz")) as archive:
                a = archive["a"]
            if a.shape != (len(d),) or not np.isfinite(a).all() or min(a) <= 0:
                raise ValueError("Unrecorded sample")
            ref = dict(min_m_s2=a.min(), max_m_s2=a.max(), **statistics(a, w))
            for k, v in ref.items():
                if not np.isclose(float(row[k]), v, rtol=0, atol=1e-10):
                    raise ValueError((key, k, v, row[k]))
            if a.max() > float(row["ideal_m_s2"]) + 1e-6:
                raise ArithmeticError("Outside supply budget")
            data[key] = a.round(8).tolist()
    if set(data) != {k + "_" + m for k in (*ORDER, "zaku_low") for m in ("instant", "swing")}:
        raise ValueError("Wrong rigs")
    return dict(level=4, source=file_digest(path / "fields.csv"), samples=data)


def contact(folder):
    with (folder / "approach.csv").open() as f:
        rows = list(csv.DictReader(f))
    traces = {}
    for k, mass in (("rx78", 60000), ("zaku", 74500)):
        for mode in ("fixed10", "retime10"):
            tag = k + "_" + mode
            (row,) = [
                r for r in rows if r["case"] == mode and r["vehicle"] == k and float(r["dt_s"]) == 0.0001
            ]
            with np.load(folder / (tag + ".npz")) as z:
                t = z["t"] - float(row["planned_contact_s"])
                force = (z["force_l"][:, 2] + z["force_r"][:, 2]) / (mass * 9.80665)
            w = (t >= -0.085) & (t <= 0.32)
            peak = np.max(np.convolve(force[w], np.ones(100) / 100, "valid"))
            if (
                abs(max(force[w]) - float(row["landing_g"])) > 1e-7
                or abs(peak - float(row["avg_10ms_g"])) > 1e-7
            ):
                raise ArithmeticError("Peak or moving mean differs from original")
            v = (t >= -0.03) & (t <= 0.18)
            if np.max(np.abs(np.diff(t[v]) - 0.0001)) > 1e-10:
                raise ValueError("Nonuniform contact samples")
            traces[tag] = dict(
                start_ms=float(1000 * t[v][0]), dt_ms=0.1, weight=force[v].round(7).tolist()
            )
    return dict(source=file_digest(folder / "approach.csv"), traces=traces)


def jump():
    # The archived display clock is 0.1 ms before output decimation.
    z = read(FILM / "replay/surface-rx78.json")["catch"]
    t = np.asarray(z["t"])
    h = np.asarray(z["com"])[:, 2]
    row = z["summary"]
    i = np.searchsorted(t, row["touchdown"])
    if row["dt_s"] != 0.0001 or abs(row["rise_from_stand_m"] - max(h) + h[0]) > 0.001:
        raise ValueError("Different jump")
    ix = [
        0,
        int(np.argmin(h)),
        int(np.argmin(abs(t - row["takeoff"]))),
        int(np.argmax(h)),
        int(np.argmin(abs(t - 8))),
        int(i),
        int(i + np.argmin(h[i:])),
        len(h) - 1,
    ]
    if not np.all(np.diff(ix) > 0):
        raise ValueError("Unordered poses")
    return {
        k: [z[k][i] for i in ix] if isinstance(z[k], list) and len(z[k]) == len(t) else z[k]
        for k in ("t", "q", "base", "com", "world", "u", "aim", "mouths", "ids", "summary")
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--fleet", type=Path, default=FILM / "fleet")
    p.add_argument("--landing", type=Path, default=FILM / "flare")
    p.add_argument("--out", type=Path, default=OUT)
    a = p.parse_args()
    pack(a.out / "data/fields.json", field(a.fleet))
    pack(a.out / "data/contact.json", contact(a.landing))
    pack(a.out / "replay/observed-vertical.json", jump())
