"""Production renderer for the AMBAC study. All frames are generated offline."""

import argparse
import base64
import json
import subprocess
from contextlib import contextmanager
from pathlib import Path

import numpy as np
from playwright.sync_api import sync_playwright

from ambac.twin.rig import compression, offset

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / "results/twin"
P = BASE / "profiles"
OUT = BASE / "five"
SRC = ROOT / "viewer/twin/study"
CACHE = ROOT / ".local-study"
FIG = CACHE / "figures"
FIVE = ("rx78", "zaku", "ball", "zeong", "oggo")
SIX = (*FIVE, "oggo_deployed")
SEVEN = (*SIX, "ball_slanted")


def read(path):
    return json.loads(path.read_text())


def profile(name):
    return P / ("variants" if "_" in name else "") / name


def fetch_meta(name, *, film=False):
    k = name.split("_")[0]
    human = k in ("rx78", "zaku")
    rig = read(profile(name) / "rig.json")
    m = dict(id=name, key=k, rig=rig, human=human)
    if human:
        info = read(P / k / "appearance.json")
        m.update(
            file=(P / k / "body.glb").as_uri(),
            offset=offset(k).tolist(),
            soft=compression(k),
            visual=info["joints"],
        )
    elif name == k and not film:
        path = ROOT / "assets/public-models/study" / ("ball_aligned" if k == "ball" else k)
        m.update(file=(path / (k + ".glb")).as_uri())
    return m


def at(z, t):
    i = int(np.argmin(abs(z["t"] - t)))
    data = {n: z[k][i].tolist() for n, k in (("q", "qpos"), ("c", "com"), ("u", "u"))}
    if "gimbal" in z:
        data["g"] = z["gimbal"][i].tolist()
    return data


@contextmanager
def browser(name, *, soft=False):
    CACHE.mkdir(exist_ok=True, parents=True)
    bundle = CACHE / (name + ".js")
    subprocess.run(
        [
            ROOT / "node_modules/.bin/esbuild",
            SRC / (name + ".js"),
            "--bundle",
            "--format=iife",
            "--outfile=" + str(bundle),
        ],
        check=True,
        cwd=ROOT,
    )
    entry = CACHE / (name + ".html")
    entry.write_text(
        '<!doctype html><html lang="zh"><meta charset="utf-8"><title>AMBAC</title><body><script src="'
        + bundle.name
        + '"></script></body></html>'
    )
    with sync_playwright() as pw:
        flags = (
            ["--enable-unsafe-swiftshader"]
            if soft
            else ["--enable-gpu", "--use-gl=angle", "--use-angle=gl", "--ignore-gpu-blocklist"]
        )
        with pw.chromium.launch(
            channel="chrome", args=["--no-sandbox", "--allow-file-access-from-files", *flags]
        ) as b:
            page = b.new_page(viewport={"width": 1440, "height": 900})
            page.on("pageerror", lambda err: print("JS error", str(err)[:300], flush=True))
            page.on("console", lambda c: print(c.text[:220], flush=True) if c.type == "error" else None)
            page.goto(entry.as_uri())
            yield page


def stills(soft=False):
    FIG.mkdir(exist_ok=True, parents=True)
    with browser("stills", soft=soft) as page:
        page.evaluate("items=>setup(items)", [fetch_meta(k) for k in SEVEN])
        manifest = {}

        def shoot(k, suffix, cam, mode="physical", w=1030, h=1050, **opts):
            r = page.evaluate(
                "args=>still(args)", [k, dict(w=w, h=h, dir=cam, mode=mode, fit=True, **opts)]
            )
            stem = f"{k}-{suffix}"
            (FIG / (stem + ".webp")).write_bytes(base64.b64decode(r["data"]))
            manifest[stem] = r["fit"]

        for k in FIVE:
            cam = {
                "rx78": [1, 0.68, 0.23],
                "zaku": [1, 0.6, 0.22],
                "ball": [0.62, 1, 0.39],
                "zeong": [1, 0.68, 0.31],
                "oggo": [1, 0.88, 0.41],
            }[k]
            shoot(k, "hero", cam, "art", w=1420, h=1400)
            shoot(k, "front", [1, 0, 0], "art", w=1040, h=1210)
            shoot(k, "aft", [-1, -0.6, -0.27], "art")
            shoot(k, "rig", cam, reference=True, arrows=True)
            shoot(k, "nozzle", [-0.75, 0.74, -0.68], reference=True, arrows=True, aux=True)
            shoot(k, "datum", cam)
            print(k, "shot", flush=True)
        for k in SIX:
            with np.load(P / "attitude/records" / (k + "_slew_combined_open.npz")) as z:
                for i, w in enumerate([0, 0.36, 0.69, 1]):
                    frame = at(z, w * (z["t"][-1] - 2))
                    shoot(k, f"move{i}", [1, 0.72, 0.21], w=600, h=540, frame=frame)
                    if k in ("rx78", "zaku"):
                        shoot(k, f"pose{i}", [1, 0.72, 0.21], "art", w=610, h=600, frame=frame)
            if k == "oggo_deployed":
                shoot(k, "rig", [1, 0.88, 0.41], reference=True, arrows=True)
        for k in SEVEN:
            with np.load(P / "departures" / (k + ".npz")) as z:
                for i, t in enumerate([0, 5, 10.8, 17.2, 24.6]):
                    frame = at(z, t)
                    shoot(k, f"exit{i}", [0.2, -1, 0.35], w=640, h=516, frame=frame, fire=True)
                    if k in ("rx78", "zaku"):
                        shoot(k, f"art{i}", [0.2, -1, 0.35], "art", w=640, h=530, frame=frame)
        (FIG / "manifest.json").write_text(json.dumps(manifest, indent=2))
        print("Created", len(manifest), "stills", flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--software", action="store_true")
    args = cli.parse_args()
    stills(args.software)
