"""Recover the clocks independently of the labels in the paper, film and offline atlas."""

import csv
from decimal import Decimal
from types import SimpleNamespace

import numpy as np

from ambac.twin.control.gate import digest, file_digest
from ambac.twin.pace import Timed
from scripts.conference.atlas_data import HZ, MODES, collect, valid_ticks
from scripts.conference.media import OUT, read


def check_csv(records, path):
    expected = {
        (k, str(row["axis"]), mode, view): row[mode][view]
        for k, group in records["vehicles"].items()
        for row in group
        for mode in MODES
        for view in ("quick", "fixed")
    }
    durations = []
    missing = 0
    with path.open(encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            key = tuple(row[k] for k in ("vehicle", "axis", "mode", "clock"))
            if key not in expected:
                raise ValueError(f"Unexpected or duplicate row {key!r}")
            entry = expected.pop(key)
            if row["verified"] != str(int(entry is not None)):
                raise ValueError(f"Unmatched acceptance {key!r}")
            if entry is None:
                if row["duration_s"] or not row["reason"]:
                    raise ValueError(f"Missing data must retain a blank clock and a reason {key!r}")
                missing += 1
            else:
                if row["reason"] or not row["duration_s"]:
                    raise ValueError(f"Missing measurement {key!r}")
                dt = Decimal(row["duration_s"])
                if not dt.is_finite() or dt * HZ != valid_ticks(entry["ticks"]):
                    raise ValueError(f"Wrong clock {key!r}")
                durations.append(float(dt))
    if expected or not durations:
        raise ValueError("Incomplete timing table")
    return dict(positive=len(durations), missing=missing, min_s=min(durations), max_s=max(durations))


def check_shapes(records, folder):
    shapes = read(folder / "shapes.json")
    paths = [folder / (f + ".json") for f in ("sphere", "practice", "expanded")]
    if shapes["sources"] != [file_digest(p) for p in paths]:
        raise ValueError("Mismatched coefficient source")
    raw = sum((read(p)["results"] for p in paths), [])
    library = shapes["trajectories"]
    count = 0
    for k, group in records["vehicles"].items():
        for row in group:
            tag = f"{k}-{row['axis']:02}"
            curve = library.pop(tag).copy()
            witness = raw[curve.pop("index")]
            if digest(curve) != witness["controls"] or (witness["vehicle"], witness["axis"]) != (
                k,
                row["axis"],
            ):
                raise ValueError(f"Changed shape {tag}")
            # The time integral depends only on phase coefficients. No geometry sampling here.
            axis = SimpleNamespace(key=tag, course=None, gates=[0.0, 1.0])
            motion = Timed(axis, curve["clock_coefficients"])
            if not np.isclose(
                motion.seconds() * HZ, valid_ticks(row["limbs"]["quick"]["ticks"]), rtol=0, atol=1e-8
            ):
                raise ValueError(f"Phase clock mismatch {tag}")
            count += 1
    if library:
        raise ValueError("Extra shapes")
    return count


def check_repeat(r, view):
    count = valid_ticks(r["cycles"])
    action = valid_ticks(r["writes"]) / HZ
    info = view["summary"]
    t = np.array(view["t"])
    phi = np.array(view["error"])
    if (
        info["vehicle"] != r["vehicle"]
        or count != info["cycles"]
        or r["total_deg"] != 30 * count
        or t.shape != phi.shape
        or t.ndim != 1
        or not len(t)
        or not np.isfinite(t).all()
        or not np.isfinite(phi).all()
        or t[0] != 0
        or np.any(np.diff(t) <= 0)
        or not np.isclose(t[-1], action + 2, rtol=0, atol=1e-7)
        or not np.isclose(info["time"], action, rtol=0, atol=1e-7)
        or not np.allclose(
            [
                v
                for name in ("nominal", "refined")
                for v in (r[name]["time_s"], count * r[name]["cycle_s"])
            ],
            action,
            rtol=0,
            atol=1e-7,
        )
    ):
        raise ValueError("Wrong initial timestamp, command clock or coast")
    # No interpolation. Check that every published cycle boundary has an actual frame.
    marks = np.arange(count + 1) * (action / count)
    frames = [np.argmin(abs(t - u)) for u in marks]
    if (
        not np.allclose(t[frames], marks, rtol=0, atol=1e-7)
        or not np.allclose(phi[frames], 30 * np.arange(count, -1, -1), rtol=0, atol=0.001)
        or max(abs(phi[frames[-1] :])) > 0.001
    ):
        raise ValueError("Wrong frame or residual angle")
    return count


def audit(root=OUT):
    records = collect(root / "data")
    if read(root / "data/atlas.json") != records:
        raise ValueError("Updated records were not exported")
    check = check_csv(records, root / "atlas.csv")
    check["clocks"] = check_shapes(records, root / "data")
    trials = read(root / "data/repeat.json")["trials"]
    keys = [f"repeat-{r['vehicle']}-{r['cycles']}" for r in trials]
    if len(keys) != len(set(keys)) or set(keys) != {
        p.stem for p in (root / "replay").glob("repeat-*.json")
    }:
        raise ValueError("Unmatched replay")
    check["sequences"] = len(keys)
    check["cycles"] = sum(
        check_repeat(r, read(root / "replay" / (key + ".json")))
        for r, key in zip(trials, keys, strict=True)
    )
    return check


if __name__ == "__main__":
    print(audit())
