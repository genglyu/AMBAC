"""Frame-accurate offline Three.js shoot. Only the team's supplied files are served."""

import argparse
import base64
import http.server
import json
import os
import subprocess
import threading
import time
from pathlib import Path
from urllib.parse import unquote, urlparse

from playwright.sync_api import sync_playwright

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
WORK = ROOT / ".local-study" / "film"
WEB = WORK / "web"
ASSETS = ROOT / "assets" / "test-MS-models"
OUTPUT = ROOT / "results" / "film"
VIDEO = OUTPUT / "edit" / "media"
FPS = 30


class Source(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def translate_path(self, path):
        url = unquote(urlparse(path).path)
        home, name = (
            (ASSETS, url[len("/assets/") :]) if url.startswith("/assets/") else (WEB, url.lstrip("/"))
        )
        if home == WEB and name.endswith(".json"):
            home = OUTPUT / "replay"
        file = (home / name).resolve()
        return str(file if file.is_relative_to(home) and file.is_file() else WEB / "404")


def setup():
    for d in (WEB, VIDEO, WORK / "preview"):
        d.mkdir(exist_ok=True, parents=True)
    (WEB / "index.html").write_text(
        '<!doctype html><html lang="zh-CN"><meta charset="utf-8"><body style="background:black;margin:0"><script src="film.js"></script></body></html>'
    )
    subprocess.run(
        [
            ROOT / "node_modules" / ".bin" / "esbuild",
            HERE / "film.js",
            "--bundle",
            "--format=iife",
            "--log-level=warning",
            "--outfile=" + str(WEB / "film.js"),
        ],
        check=True,
        cwd=ROOT,
    )


def camera(play, desktop=False):
    args = ["--disable-dev-shm-usage", "--enable-gpu", "--ignore-gpu-blocklist"]
    env = dict(os.environ)
    icd = Path("/usr/share/vulkan/icd.d/nvidia_icd.json")
    if icd.exists() and not desktop:
        args += [
            "--use-angle=vulkan",
            "--enable-features=Vulkan",
            "--disable-vulkan-surface",
            "--ozone-platform=headless",
        ]
        env["VK_DRIVER_FILES"] = str(icd)
    return play.chromium.launch(channel=os.environ.get("AMBAC_CHROME", "chrome"), args=args, env=env)


def capture(page, t, quality=0.97):
    data = page.evaluate("([t,q])=>window.shoot(t,q)", [t, quality])
    return base64.b64decode(data.partition(",")[2])


def main():
    p = argparse.ArgumentParser()
    p.add_argument("scenes", nargs="*")
    p.add_argument("--poster", nargs="+", type=float)
    p.add_argument("--test", type=int)
    p.add_argument("--software", action="store_true")
    p.add_argument("--debug", action="store_true")
    p.add_argument("--overwrite", action="store_true")
    p.add_argument("--sheet", type=Path, default=WORK / "cuts.json")
    args = p.parse_args()
    setup()
    config = json.loads(args.sheet.read_text())
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Source)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    jobs = [q for q in config if (not args.scenes or q["id"] in args.scenes)]
    if not jobs:
        raise ValueError("Empty shot list")
    with sync_playwright() as play:
        browser = camera(play, args.software)
        page = None
        for index, item in enumerate(jobs):
            tag = item["id"]
            frames = item["frames"] if args.test is None else args.test
            filename = (WORK / "preview" if args.test else VIDEO) / (tag + ".mp4")
            if not args.overwrite and not args.poster and not args.test and filename.exists():
                continue
            if page is None or index % 8 == 0:
                if page:
                    page.close()
                page = browser.new_page(viewport={"width": 1920, "height": 1080})
                page.on("pageerror", lambda error: print("JS", error, flush=True))
                if args.debug:
                    page.on("console", lambda msg: print(msg.text[:180], flush=True))
                page.goto(f"http://127.0.0.1:{server.server_port}/index.html")
                print(page.evaluate("window.device"), flush=True)
                page.wait_for_function("()=>window.healthy()", timeout=12000)
            t = time.monotonic()
            page.evaluate("s=>window.ready(s)", item)
            print("loaded", tag, round(time.monotonic() - t, 2), flush=True)
            if args.poster:
                for f in args.poster:
                    jpg = capture(page, f * item["frames"] / FPS, 0.965)
                    (WORK / "preview" / f"{tag}-{round(1000 * f):03d}.jpg").write_bytes(jpg)
                continue
            out = filename.with_suffix(".partial.mp4")
            with subprocess.Popen(
                [
                    "ffmpeg",
                    "-y",
                    "-loglevel",
                    "error",
                    "-f",
                    "image2pipe",
                    "-vcodec",
                    "mjpeg",
                    "-framerate",
                    str(FPS),
                    "-i",
                    "pipe:0",
                    "-an",
                    "-vf",
                    "scale=in_range=full:out_range=tv:out_color_matrix=bt709,format=yuv420p",
                    "-c:v",
                    "libx264",
                    "-threads",
                    "8",
                    "-preset",
                    "veryfast",
                    "-crf",
                    "13",
                    "-g",
                    "30",
                    "-bf",
                    "2",
                    "-color_primaries",
                    "bt709",
                    "-colorspace",
                    "bt709",
                    "-color_trc",
                    "bt709",
                    "-movflags",
                    "+faststart",
                    out,
                ],
                stdin=subprocess.PIPE,
            ) as ff:
                for frame in range(frames):
                    ff.stdin.write(capture(page, frame / FPS))
                ff.stdin.close()
                if ff.wait() != 0:
                    raise RuntimeError("Encoding failed")
            out.replace(filename)
            print("rendered", tag, frames, round(frames / (time.monotonic() - t), 1), "fps", flush=True)
        browser.close()
    server.shutdown()


if __name__ == "__main__":
    main()
