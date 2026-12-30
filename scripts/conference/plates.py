"""Calibrated viewpoints for print. Sequences share their scale and camera."""

import argparse
import json
import tempfile
from pathlib import Path

import numpy as np

from ambac.twin.design_data import ORDER
from scripts.conference.camera import stills, studio
from scripts.conference.media import FILM, OUT, ROOT, WORK, read
from scripts.conference.panels import GROUPS


def exhibition():
    for key in ORDER:
        axis = [1.0, -0.75, 0.22] if key != "ball" else [1.0, -0.9, 0.32]
        view = dict(key=key, axis=axis, w=880, h=924, time=0, fit=True, fill=0.91, fov=20)
        yield f"model-{key}", view
        yield f"body-{key}", view | dict(mechanics=True)
        clips = read(OUT / "replay" / f"{key}.json")
        aid = clips["assist"]
        thrust = np.sum(aid["u"], axis=1)
        chosen = int(np.argmax(thrust))
        yield f"assist-{key}", view | dict(which="assist", time=aid["t"][chosen])
        series = clips["rated"]
        moment = int(np.argmax(series["spin"]))
        yield f"peak-{key}", view | dict(time=series["t"][moment], ortho=True, fill=0.86)


def demonstration():
    for label in ("limbs", "reciprocal", "wheel", "spin_off", "spin_on"):
        key = "mech-" + label
        z = read(FILM / "replay" / f"{key}.json")
        times = np.linspace(0, z["end"], 5 if label in ("limbs", "reciprocal") else 3)
        view = dict(
            key=key, w=700, h=700, span=28, target=[0, 0, -0.6], axis=[1, -0.38, 0.73], ortho=True
        )
        for i, t in enumerate(times):
            yield f"{label}-{i}", view | dict(time=float(t))
    for key in ("rx78", "ball", "zeong", "oggo"):
        clips = read(OUT / "replay" / f"{key}.json")
        stop = clips["rated"]["summary"]["time"]
        times = np.linspace(0, stop, 6)
        for i, t in enumerate(times):
            view = dict(key=key, axis=[1, -0.72, 0.35], w=742, h=742, ortho=True, time=float(t))
            yield f"turn-{key}-{i}", view | dict(fitTimes=times.tolist(), fill=0.87)


def movement():
    for which in ("turn", "barrel", "axial", "scissors-a"):
        z = read(ROOT / f"results/motion/space/{which}.json")
        step = len(z["t"]) // 2
        yield (
            "move-" + which,
            dict(
                key="rx78",
                which=which,
                mode="space",
                w=930,
                h=860,
                target=z["com"][step],
                time=z["t"][step],
                axis=[0.75, -1, 0.41],
                ortho=True,
                fit=True,
            ),
        )
    for key, item in (("rx78", "bare"), ("rx78", "rifle"), ("zaku", "launcher")):
        name = f"armed/{key}-{item}" if item != "bare" else key
        z = read(ROOT / f"results/motion/{name}.json")
        for j, t in enumerate((3.4, 3.75, 4.2, 4.6, 5.1, 5.56, 6.0)):
            x = float(np.interp(t, z["t"], np.array(z["com"])[:, 0]))
            yield (
                f"track-{key}-{item}-{j}",
                dict(
                    key=key,
                    which=item,
                    mode="ground",
                    w=1360 if item == "launcher" else 1080,
                    h=920,
                    target=[x + (4 if item == "launcher" else 0), 0, 11.25],
                    time=t,
                    axis=[0, -1, 0],
                    ortho=True,
                    span=24.0,
                ),
            )
        if item == "bare":
            continue
        for suffix, t in (("air", 4.0), ("step", 6.3)):
            x, y, h = [float(np.interp(t, z["t"], v)) for v in np.array(z["com"]).T]
            yield (
                f"gear-{item}-{suffix}",
                dict(
                    key=key,
                    which=item,
                    mode="ground",
                    w=1056,
                    h=900,
                    time=t,
                    target=[x, y, h],
                    axis=[0.64, -1, 0.14],
                    fit=True,
                ),
            )


def matched():
    for action in ("loop", "swing", "back", "spread", "open"):
        key = "mech-demo-" + action
        z = read(OUT / f"replay/{key}.json")
        for i, t in enumerate(np.linspace(0, z["end"], 7)):
            yield (
                f"{action}-{i}",
                dict(
                    key=key,
                    time=float(t),
                    w=676,
                    h=676,
                    span=25,
                    target=[0, 0, -1.0],
                    axis=[1, -0.36, 0.7],
                    ortho=True,
                ),
            )


def near():
    source = read(OUT / "data/clearance.json")
    t = source["seconds"][source["index"]]
    for j, u in enumerate(([0.88, -1, 0.30], [0.7, -1, -0.4], [1, -0.25, -0.4], [0.05, -1, -0.38])):
        yield (
            f"near-{j}",
            dict(key="zeong", time=t, axis=u, w=1020, h=1030, fit=True, ortho=True, mechanics=True),
        )


def cycles():
    z = read(OUT / "replay/repeat-rx78-6.json")
    T = z["summary"]["time"]
    step = T / 6
    candidates = np.flatnonzero(np.array(z["t"]) <= step)
    diff = np.max(np.abs(np.array(z["q"])[candidates] - z["q"][0]), axis=1)
    t = z["t"][int(np.argmax(diff))]
    times = sorted((step * np.arange(7)).tolist() + (step * np.arange(6) + t).tolist())
    for j, time in enumerate(times):
        yield (
            f"roll-{j}",
            dict(
                key="rx78",
                which="repeat6",
                time=time,
                ortho=True,
                span=27.0,
                w=752,
                h=752,
                target=[0, 0, 0],
                axis=[1, -0.85, -0.33],
            ),
        )
    for key in ORDER:
        z = read(OUT / f"replay/{key}.json")
        t = z["rated"]["summary"]["time"]
        for j, time in enumerate((0.0, t)):
            yield (
                f"shape-{key}-{j}",
                dict(
                    key=key,
                    time=time,
                    w=754,
                    h=782,
                    fixed=True,
                    at=[0, 0, 0],
                    ortho=True,
                    axis=[1, -0.85, 0.33],
                    fitTimes=[0, t],
                    fill=0.92,
                ),
            )


def joint():
    """Keep the same projection and clock for all three Ball maneuvers."""
    panel = read(OUT / "data/showcase.json")
    for k in ORDER:
        mode = panel["vehicles"][k]["allow"]["mode"]
        name = f"observed-joint-{k}-{mode}"
        clip = read(OUT / f"replay/{name}.json")
        pose = clip["t"][int(np.argmax(clip["spin"]))]
        angle = {
            "rx78": [1, -0.75, 0.22],
            "zaku": [1, -0.75, 0.22],
            "ball": [1, -0.83, 0.33],
            "zeong": [0.75, 0.92, 0.18],
            "oggo": [1, -0.75, 0.22],
        }[k]
        yield (
            f"pick-{k}",
            dict(
                key=k,
                which=name,
                axis=angle,
                w=916,
                h=920,
                ortho=True,
                fit=True,
                fill=0.87,
                time=pose,
                thrust=False,
            ),
        )
    for mode in ("limbs", "both", "jets"):
        for j, time in enumerate((0.76, 1.52, 2.28, 3.88, 4.36)):
            yield (
                f"sync-{mode}-{j}",
                dict(
                    key="ball",
                    which=f"observed-joint-ball-{mode}",
                    time=time,
                    axis=[0.85, 0.85, 0.35],
                    w=748,
                    h=690,
                    target=[1.6, 0, -0.75],
                    ortho=True,
                    span=27.2,
                    thrust=False,
                ),
            )


STAGES = {
    "joint": joint,
    "cycles": cycles,
    "near": near,
    "fleet": exhibition,
    "principle": demonstration,
    "motion": movement,
    "matched": matched,
    **GROUPS,
}


def render_group(dest, planned, *, partial=False):
    """Render off to the side. Keep sibling views when regenerating selected plates."""
    dest.mkdir(exist_ok=True, parents=True)
    record_path = dest / "plates.json"
    previous = read(record_path) if partial and record_path.exists() else {}
    with tempfile.TemporaryDirectory(dir=dest) as tmp:
        stage = Path(tmp)
        with studio() as page:
            stills(page, planned, stage)
        updated = read(stage / "plates.json")
        if {k: r["spec"] for k, r in updated.items()} != planned:
            raise ValueError("Rendered view list differs from the planned targets")
        records = previous | updated
        views = {k: r["spec"] for k, r in records.items()}
        for filename, data in (("views.json", views), ("plates.json", records)):
            (stage / filename).write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n")
        for key in planned:
            image = stage / (key + ".png")
            image.replace(dest / image.name)
        for filename in ("views.json", "plates.json"):
            (stage / filename).replace(dest / filename)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("parts", nargs="*", choices=list(STAGES))
    p.add_argument("--scale", type=float, default=1.0)
    p.add_argument("--preview", action="store_true")
    p.add_argument("--targets", nargs="+")
    a = p.parse_args()
    if not 0 < a.scale < np.inf:
        p.error("A finite positive scale is required")
    if a.targets:
        wanted = {k for group in a.parts or STAGES for k, _ in STAGES[group]()}
        if missing := set(a.targets) - wanted:
            p.error("Unrecognized camera views: " + ", ".join(sorted(missing)))
    directory = WORK / ("draft" if a.preview else "plates")
    for group in a.parts or list(STAGES):
        planned = {
            k: v | dict(w=round(v["w"] * a.scale), h=round(v["h"] * a.scale))
            for k, v in STAGES[group]()
            if not a.targets or k in a.targets
        }
        if not planned:
            continue
        render_group(directory / group, planned, partial=bool(a.targets))


if __name__ == "__main__":
    main()
