"""Loopback-only renderer for measured trajectories and print-resolution 3D plates."""

import argparse
import base64
import http.server
import json
import os
import subprocess
import threading
from contextlib import contextmanager
from pathlib import Path
from urllib.parse import unquote, urlparse

from playwright.sync_api import sync_playwright

from scripts.conference.media import FILM, OUT, ROOT, WORK
from scripts.documentary.render import ASSETS, camera

HERE = Path(__file__).resolve().parent
WEB = WORK / "studio"


def launch(playwright):
    """Allow software for proofs. Keep the Vulkan surface for the GPU compositor."""
    config = os.environ.get("AMBAC_RENDERER", "vk")
    icd = Path("/usr/share/vulkan/icd.d/nvidia_icd.json")
    if config == "default" or not icd.is_file():
        return camera(playwright, desktop=True)
    args = [
        "--disable-dev-shm-usage",
        "--enable-gpu",
        "--ignore-gpu-blocklist",
        "--ozone-platform=headless",
    ]
    env = dict(os.environ, VK_DRIVER_FILES=str(icd))
    if config == "vk":
        args.extend(["--use-angle=vulkan", "--enable-features=Vulkan"])
    elif config == "egl":
        args.extend(["--use-gl=angle", "--use-angle=gl-egl"])
        env["__EGL_VENDOR_LIBRARY_FILENAMES"] = "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
    else:
        raise ValueError("Unknown rendering backend")
    return playwright.chromium.launch(
        channel=os.environ.get("AMBAC_CHROME", "chrome"), args=args, env=env
    )


def routes(data=None):
    return {
        "new": (data or OUT / "replay").resolve(),
        "measure": OUT / "data",
        "former": FILM,
        "assets": ASSETS.resolve(),
        "course": ROOT / "results/motion",
        "charts": WORK / "charts",
        "cue": WORK / "cue",
    }


def source_file(path, index):
    name = unquote(urlparse(path).path).lstrip("/")
    home = WEB
    for route, directory in index.items():
        if name.startswith(route + "/"):
            name = name[len(route) + 1 :]
            home = directory
            break
    else:
        if name.startswith("mech-demo-") and name.endswith(".json"):
            home = index["new"]
        elif name.endswith(".json"):
            home = FILM / "replay"
    requested = (home / name).resolve()
    return requested if requested.is_relative_to(home) and requested.is_file() else WEB / "404"


class Server(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def translate_path(self, path):
        return str(source_file(path, self.server.index))


def bundle():
    WEB.mkdir(exist_ok=True, parents=True)
    (WEB / "index.html").write_text(
        '<!doctype html><html lang="zh-CN"><meta charset="UTF-8"><link rel="icon" href="data:,">'
        '<style>body{margin:0;background:#080f17}</style><body><script src="/camera.js"></script></body></html>'
    )
    subprocess.run(
        [
            ROOT / "node_modules/.bin/esbuild",
            HERE / "frames.js",
            "--bundle",
            "--format=iife",
            "--log-level=warning",
            "--outfile=" + str(WEB / "camera.js"),
        ],
        check=True,
        cwd=ROOT,
    )


@contextmanager
def studio(*, data=None, debug=False):
    bundle()
    with http.server.ThreadingHTTPServer(("127.0.0.1", 0), Server) as server:
        server.daemon_threads = True
        server.index = routes(data)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with sync_playwright() as playwright:
                browser = launch(playwright)
                page = browser.new_page(viewport=dict(width=1920, height=1080))
                errors = []
                page.on("pageerror", lambda e: errors.append(str(e)))
                page.on("requestfailed", lambda r: errors.append(r.url))
                if debug:
                    page.on("console", lambda m: print(m.type, m.text, flush=True))
                try:
                    page.goto(f"http://127.0.0.1:{server.server_port}/index.html", wait_until="load")
                    if errors:
                        raise RuntimeError(errors)
                    print("Render", page.evaluate("window.device"), flush=True)
                    if not page.evaluate("window.healthy()"):
                        raise RuntimeError("Renderer unavailable at startup")
                    yield page
                    if errors or not page.evaluate("window.healthy()"):
                        raise RuntimeError(errors or "WebGL context lost")
                finally:
                    browser.close()
        finally:
            server.shutdown()
            thread.join()


def decode(url):
    assert url.startswith("data:image/")
    return base64.b64decode(url.partition(",")[2], validate=True)


def stills(page, jobs, dest):
    dest.mkdir(exist_ok=True, parents=True)
    records = {}
    for key, spec in jobs.items():
        if Path(key).name != key:
            raise ValueError(key)
        result = page.evaluate("s=>window.plate(s)", spec)
        (dest / (key + ".png")).write_bytes(decode(result.pop("url")))
        records[key] = dict(spec=spec, **result)
        if result["bounds"]["clip"] and not spec.get("detail", False):
            raise ValueError(f"Truncated silhouette on {key}")
        print("Plate", key, flush=True)
    (dest / "plates.json").write_text(json.dumps(records, ensure_ascii=False, indent=2) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("shots", type=Path)
    p.add_argument("--data", type=Path)
    p.add_argument("--output", type=Path, default=WORK / "plates")
    p.add_argument("--debug", action="store_true")
    a = p.parse_args()
    with studio(data=a.data, debug=a.debug) as page:
        stills(page, json.loads(a.shots.read_text()), a.output)


if __name__ == "__main__":
    main()
