"""Join verified 90-degree rotations to a local, offline directional heat map."""

import csv
import json
import warnings
from pathlib import Path

from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "results" / "directions"


def load_grid(filename):
    data = {}
    with (DEST / filename).open(encoding="utf8") as handle:
        for row in csv.DictReader(handle):
            if row["valid"] != "True" or abs(float(row["target_angle_deg"]) - 90) > 1e-6:
                raise ValueError("Invalid quarter-turn trial")
            key = int(row["case"])
            axis = [float(row[f"axis_{k}"]) for k in "xyz"]
            q = [float(row[f"goal_{k}"]) for k in "wxyz"]
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", UserWarning)
                euler = Rotation.from_quat(q, scalar_first=True).as_euler("ZYX", degrees=True)
            item = data.setdefault(
                key,
                dict(
                    az=int(row["az_deg"]),
                    el=int(row["el_deg"]),
                    axis=axis,
                    euler=euler.round(9).tolist(),
                    q=q,
                ),
            )
            assert item["q"] == q
            item[row["mode"]] = dict(
                time=float(row["duration_s"]),
                mass=float(row["propellant_kg"]),
                work=float(row["positive_work_J"]) / 1e3,
                error=float(row["hold_error_deg"]),
                cycles=int(row["cycles"]),
            )
    assert len(data) == 266 and all(
        all(m in r for m in ("ambac", "hybrid", "jets")) for r in data.values()
    )
    return list(data.values())


def build():
    data = load_grid("quarter_turn.csv")
    refined = load_grid("refine_36.csv")
    for d, r in zip(data, refined, strict=True):
        assert d["q"] == r["q"]
        d["refined"] = {key: r[key] for key in ("ambac", "hybrid", "jets")}
    load = json.dumps(data, separators=(",", ":"), allow_nan=False)
    template = (ROOT / "viewer" / "atlas.html").read_text(encoding="utf8")
    (DEST / "index.html").write_text(template.replace("QUARTER_TURNS", load), encoding="utf8")


if __name__ == "__main__":
    build()
