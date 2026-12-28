"""Render report illustrations and pull stills from the verified shot media."""

import base64
import http.server
import subprocess
import threading
from concurrent.futures import ThreadPoolExecutor

from playwright.sync_api import sync_playwright

from scripts.documentary.edit import EDIT, FPS, WORK, scheduled
from scripts.documentary.render import Source, camera, setup

IMGS = WORK / "figures"
VIEWS = {
    "rx78": ("rx78", [1, -0.65, 0.17], 22.7, -0.86),
    "zaku": ("zaku", [1, 0.53, 0.2], 22.0, -0.6),
    "zeong": ("zeong", [1, -0.32, 0.22], 22.0, -1.0),
    "oggo": ("oggo", [1, 0.68, 0.19], 16.8, -0.5),
    "ball": ("ball", [1, -0.52, 0.2], 21.6, -0.8),
    "hero": ("rx78", [1, 0.56, 0.09], 22.8, -0.8),
}


def portraits():
    setup()
    with http.server.ThreadingHTTPServer(("127.0.0.1", 0), Source) as server, sync_playwright() as play:
        threading.Thread(target=server.serve_forever, daemon=True).start()
        browser = camera(play)
        page = browser.new_page(viewport={"width": 1920, "height": 1080})
        page.goto(f"http://127.0.0.1:{server.server_port}/index.html")
        page.wait_for_function("()=>window.healthy()", timeout=15000)
        for name, (key, axis, span, z) in VIEWS.items():
            opts = dict(
                span=span,
                axis=axis,
                target=[2 if name == "ball" else 0, 0, z],
                tint={"oggo": 1.65, "zaku": 1.25, "zeong": 1.2}.get(key, 1),
            )
            pose = []
            if name == "hero":
                opts["roll"] = -0.16
                pose = ["rush", "quick", 0.04, dict(fixed=True)]
            data = page.evaluate("cfg=>window.portrait(cfg)", dict(key=key, pose=pose, opts=opts))
            (IMGS / (name + ".webp")).write_bytes(base64.b64decode(data.split(",")[1]))
        browser.close()
        server.shutdown()


POINTS = {
    "open": 0.116,
    "origin": 0.774,
    "loop": 0.85,
    "analog": 0.765,
    "solver": 0.728,
    "race": 0.72,
    "coverage": 0.842,
    "maps": 0.877,
    "retreat": 0.643,
    "radius": 0.8,
    "spin": 0.827,
    "impact": 0.51,
    "recovery": 0.64,
    "deploy": 0.524,
    "wire": 0.599,
    "guard": 0.817,
    "throw": 0.436,
    "draw": 0.54,
    "readiness": 0.825,
    "uniform": 0.45,
    "stance": 0.715,
    "lunar": 0.435,
    "walk": 0.5,
    "pivot": 0.537,
    "push": 0.5,
    "hoist": 0.74,
    "fixed": 0.77,
    "range": 0.44,
    "wall": 0.854,
    "runup": 0.6,
    "store": 0.36,
    "apex": 0.549,
    "brake": 0.76,
    "reach": 0.838,
    "retime": 0.861,
    "close": 0.55,
}


def still(shot):
    name = shot["id"]
    pos = round(POINTS.get(name, 0.65) * (shot["frames"] - 1))
    subprocess.run(
        [
            "ffmpeg",
            "-nostdin",
            "-loglevel",
            "error",
            "-y",
            "-threads",
            "1",
            "-ss",
            f"{pos / FPS:.7f}",
            "-i",
            EDIT / "media" / (name + ".mp4"),
            "-frames:v",
            "1",
            "-vf",
            "scale=1184:-2:flags=lanczos",
            "-c:v",
            "libwebp",
            "-quality",
            "90",
            "-threads",
            "1",
            IMGS / (name + ".webp"),
        ],
        check=True,
    )


if __name__ == "__main__":
    IMGS.mkdir(exist_ok=True, parents=True)
    with ThreadPoolExecutor(3) as pool:
        list(pool.map(still, (s for s in scheduled() if s["id"] in POINTS)))
    portraits()
