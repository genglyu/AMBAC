"""Build an offline interactive atlas from the measured, mesh-independent data."""

import argparse
import json
import subprocess
import zlib
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial import cKDTree

from . import OUT, ROOT
from .export import encoded
from .mobility import FOLDER, read
from .morphology import DIRECTORY


def pack(a, datatype="<f4"):
    return encoded(zlib.compress(a.astype(datatype).tobytes(), 6))


def fields(folder, series):
    if not series:
        for case in read(folder / "envelopes.json")["cases"]:
            yield case, case["id"]
        return
    for row in read(folder / ("fields.json" if series == "design" else "summary.json"))["cases"]:
        key, pose = row["key"], row["pose"]
        name = key + "_" + pose
        root = (
            folder / name
            if series == "mount"
            else folder / key
            if pose == "nominal"
            else folder / "variants" / name
        )
        case = read(root / "envelope.json")
        if name != case["id"] or case["delay_s"] != 0.5:
            raise ValueError(name)
        case.update(pose=series + "_" + pose, id=f"{key}_{series}_{pose}_500")
        yield case, name


def summary():
    cases = {}
    grid = None
    profiles = OUT / "profiles"
    for folder, series in (
        (FOLDER, ""),
        (DIRECTORY, ""),
        (profiles, "design"),
        (DIRECTORY / "mounts", "mount"),
    ):
        with np.load(folder / "sphere.npz") as z:
            if grid is None:
                d = z["directions"]
                faces = z["faces"]
                w = z["weight"]
                if len(d) > 65535:
                    raise ValueError("Increase mesh index precision")
                nx = 900
                ny = 450
                lat = (0.5 - (np.arange(ny) + 0.5) / ny) * np.pi
                lon = ((np.arange(nx) + 0.5) / nx - 0.5) * 2.0 * np.pi
                c = np.cos(lat)[:, None]
                v = np.stack(
                    [c * np.cos(lon), c * np.sin(lon), np.sin(lat)[:, None] * np.ones(nx)], axis=-1
                )
                _, samples = cKDTree(d).query(v)
                grid = dict(
                    d=pack(d),
                    faces=pack(faces, "<u2"),
                    weight=pack(w),
                    map=pack(samples, "<u2"),
                    nx=nx,
                    ny=ny,
                    count=len(d),
                )
            if not np.array_equal(d, z["directions"]) or not np.array_equal(faces, z["faces"]):
                raise ValueError("Regenerate both spherical studies with the same resolution")
            for c, slot in fields(folder, series):
                name = c["id"]
                item = {k: v for k, v in c.items() if isinstance(v, (float, int, str))}
                item.update(
                    q=c["q_deg"],
                    blocked=[k for k, v in c["restrictions"].items() if v["limit"] < 0],
                    limits=c["limits_deg"],
                    values=pack(z[slot]),
                    tests={k: dict(a=v["a"], axis=v["axis"]) for k, v in c["tests"].items()},
                )
                cases[name] = item
    missions = read(FOLDER / "missions.json")
    with np.load(FOLDER / "profiles.npz") as z:
        for m in missions["cases"]:
            m["curve"] = pack(z[m["id"]])
    circles = [r for r in read(FOLDER / "circles.json") if r["step_s"] > 0.009]
    roll = [r for r in read(DIRECTORY / "roll/summary.json") if r["resolution"] == 4]
    turns = read(DIRECTORY / "turns/summary.json")
    loops = read(DIRECTORY / "turns/loops.json")
    for key, info in turns.items():
        subset = [e for e in loops if e["key"] == key and e["resolution"] == 6]
        if subset:
            closed = [e for e in subset if e["mode"] == "closed" and e["passed"]]
            info["closed"] = dict(
                count=len(closed),
                median_s=float(np.median([e["total_s"] for e in closed])),
                max_s=max(e["total_s"] for e in closed),
                n_max=max(e["repeats"] for e in closed),
                additional=sum(e["mode"] == "loop_tail" and e["passed"] for e in subset),
            )
    angles = [
        {k: v for k, v in r.items() if not isinstance(v, list)} for r in read(DIRECTORY / "angular.json")
    ]
    return dict(
        large=[r for r in read(DIRECTORY / "turns/large/summary.json") if r["resolution"] == 6],
        joint=[
            {
                k: v
                for k, v in r.items()
                if k
                in ("key", "id", "name", "total_s", "work_kJ", "fuel_kg", "hold_error_deg", "reserve")
            }
            for r in read(DIRECTORY / "hybrid/trials.json")
        ],
        catalog=read(profiles / "catalog.json"),
        designTurns=read(profiles / "turns/summary.json"),
        grid=grid,
        fields=cases,
        missions=missions,
        circles=circles,
        roll=roll,
        turns=turns,
        angles=angles,
        drums=read(DIRECTORY / "drums.json"),
        shoulder=read(FOLDER / "shoulder.json"),
    )


def html(path=OUT / "mobility.html"):
    with TemporaryDirectory(prefix="ambac-mobility-") as folder:
        data = Path(folder) / "atlas.json"
        data.write_text(
            json.dumps(summary(), ensure_ascii=False, separators=(",", ":"), allow_nan=False)
        )
        subprocess.run(
            ["node", str(ROOT / "viewer/twin/build.mjs"), str(data), str(path.resolve()), "mobility"],
            cwd=ROOT,
            check=True,
        )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output", type=Path, default=OUT / "mobility.html")
    html(ap.parse_args().output)
