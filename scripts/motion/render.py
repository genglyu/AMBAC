"""Offline 1:1 time preview of measured MuJoCo states. No frame retiming."""

import argparse
import base64
import http.server
import os
import subprocess
import threading
from pathlib import Path
from urllib.parse import unquote, urlparse

from playwright.sync_api import sync_playwright

from scripts.documentary.render import ASSETS, ROOT

HERE = Path(__file__).resolve().parent
DEST = ROOT / "results/motion"
WORK = ROOT / ".local-study/motion"
FRAMES_PER_SECOND = 60
ARMED = [f"{k}-{w}" for k in ("rx78", "zaku") for w in ("rifle", "launcher")]


class Source(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def translate_path(self, path):
        key = unquote(urlparse(path).path).lstrip("/")
        root = WORK / "web"
        if key.startswith("assets/"):
            root = ASSETS
            key = key[7:]
        elif key.startswith("survey/"):
            root = ROOT / "results/film/replay"
            key = key[7:]
        elif key.startswith("state/"):
            root = DEST
            key = key[6:]
        f = (root / key).resolve()
        return str(f if f.is_relative_to(root) and f.is_file() else WORK / "404")


def build():
    web = WORK / "web"
    web.mkdir(exist_ok=True, parents=True)
    (web / "index.html").write_text(
        '<!doctype html><html lang="zh-CN"><meta charset="utf-8"><link rel="icon" href="data:,"><body style="margin:0"><script src="./motion.js"></script></body></html>'
    )
    subprocess.run(
        [
            ROOT / "node_modules/.bin/esbuild",
            HERE / "motion.js",
            "--bundle",
            "--format=iife",
            "--outfile=" + str(web / "motion.js"),
        ],
        check=True,
    )


def render(tab, key, args):
    duration, device = tab.evaluate("async x=>await window.start(...x)", [key, args.fixed])
    print(key, duration, device, flush=True)

    def get(t):
        raw = tab.evaluate("t=>window.capture(t)", float(t))
        return base64.b64decode(raw.split(",", 1)[1])

    if args.samples:
        for i, t in enumerate(args.samples):
            (WORK / f"{key}-{i:02d}.jpg").write_bytes(get(t))
        return
    cfg = [
        "ffmpeg",
        "-nostdin",
        "-y",
        "-v",
        "error",
        "-f",
        "image2pipe",
        "-framerate",
        str(FRAMES_PER_SECOND),
        "-i",
        "pipe:0",
        "-an",
        "-vf",
        "scale=in_range=full:out_range=tv:in_color_matrix=bt601:out_color_matrix=bt709,format=yuv420p",
        "-c:v",
        "libx264",
        "-threads",
        "6",
        "-preset",
        "fast",
        "-crf",
        "16",
        "-color_primaries",
        "bt709",
        "-color_trc",
        "bt709",
        "-colorspace",
        "bt709",
        "-movflags",
        "+faststart",
    ]
    folder = DEST / "armed" if key in ARMED else DEST
    path = folder / (key + ("-fixed" if args.fixed else "") + ".mp4")
    start, end = (2.0, 7.2) if args.fixed else (0.0, duration)
    frames = round((end - start) * FRAMES_PER_SECOND)
    with subprocess.Popen([*cfg, path], stdin=subprocess.PIPE) as encoder:
        for i in range(frames):
            encoder.stdin.write(get(start + i / FRAMES_PER_SECOND))
            if i % 120 == 0:
                print(key, i, "/", frames, flush=True)
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("Encoder error")


def combine(fixed):
    """Compare the same physical seconds in the lock-off, and keep each dolly take intact."""
    cmd = ["ffmpeg", "-v", "error", "-nostdin", "-y"]
    if fixed:
        cmd += [
            "-i",
            "rx78-fixed.mp4",
            "-i",
            "zaku-fixed.mp4",
            "-filter_complex",
            "hstack",
            "-crf",
            "16",
            "-preset",
            "fast",
            "-movflags",
            "+faststart",
            "AMBAC-hurdle.mp4",
        ]
        subprocess.run(cmd, cwd=DEST, check=True)
    else:
        manifest = WORK / "takes.txt"
        manifest.write_text(
            "".join(
                f"file '{os.path.relpath(DEST / (key + '.mp4'), WORK)}'\n" for key in ["rx78", "zaku"]
            )
        )
        cmd += [
            "-f",
            "concat",
            "-safe",
            "0",
            "-i",
            manifest,
            "-c",
            "copy",
            "-movflags",
            "+faststart",
            "AMBAC-motion.mp4",
        ]
        subprocess.run(cmd, cwd=DEST, check=True)


def contact_sheet():
    """One synchronized HD montage and one lossless concatenation of the four HD takes."""
    folder = DEST / "armed"
    cmd = ["ffmpeg", "-nostdin", "-v", "error", "-y"]
    inputs = [arg for key in ARMED for arg in ("-i", key + ".mp4")]
    subprocess.run(
        [
            *cmd,
            *inputs,
            "-filter_complex",
            "xstack=inputs=4:layout=0_0|w0_0|0_h0|w0_h0,scale=1920:1080:flags=lanczos",
            "-c:v",
            "libx264",
            "-threads",
            "8",
            "-crf",
            "16",
            "-preset",
            "fast",
            "-movflags",
            "+faststart",
            "AMBAC-compare.mp4",
        ],
        cwd=folder,
        check=True,
    )
    manifest = WORK / "armed.txt"
    manifest.write_text(
        "".join(f"file '{os.path.relpath(folder / (key + '.mp4'), WORK)}'\n" for key in ARMED)
    )
    subprocess.run(
        [
            *cmd,
            "-f",
            "concat",
            "-safe",
            "0",
            "-i",
            manifest,
            "-c",
            "copy",
            "-movflags",
            "+faststart",
            "AMBAC-armed.mp4",
        ],
        cwd=folder,
        check=True,
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("keys", nargs="*", default=["rx78", "zaku"])
    p.add_argument("--samples", type=float, nargs="+")
    p.add_argument("--fixed", action="store_true")
    p.add_argument("--software", action="store_true")
    args = p.parse_args()
    if args.keys == ["armed"]:
        args.keys = ARMED
    if not set(args.keys) <= {"rx78", "zaku", *ARMED}:
        p.error("Use rx78, zaku, armed, or a specific loadout")
    build()
    with http.server.ThreadingHTTPServer(("127.0.0.1", 0), Source) as server, sync_playwright() as play:
        threading.Thread(target=server.serve_forever, daemon=True).start()
        flags = [
            "--disable-dev-shm-usage",
            "--enable-gpu",
            "--ignore-gpu-blocklist",
            "--disable-gpu-compositing",
        ]
        env = dict(os.environ)
        icd = Path("/usr/share/vulkan/icd.d/nvidia_icd.json")
        if icd.exists() and not args.software:
            flags += [
                "--use-angle=vulkan",
                "--enable-features=Vulkan",
                "--disable-vulkan-surface",
                "--ozone-platform=headless",
            ]
            env["VK_DRIVER_FILES"] = str(icd)
        elif args.software:
            flags += ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"]
        browser = play.chromium.launch(
            channel=os.environ.get("AMBAC_CHROME", "chrome"), args=flags, env=env
        )
        for key in args.keys:
            page = browser.new_page(viewport={"width": 1920, "height": 1080})
            page.on("pageerror", lambda e: print(e, flush=True))
            page.on(
                "console", lambda msg: print(msg.text[:300], flush=True) if msg.type == "error" else None
            )
            page.goto(f"http://127.0.0.1:{server.server_port}/index.html")
            render(page, key, args)
            page.close()
        browser.close()
        server.shutdown()
    if not args.samples and args.keys == ["rx78", "zaku"]:
        combine(args.fixed)
    if not args.samples and not args.fixed and args.keys == ARMED:
        contact_sheet()


if __name__ == "__main__":
    main()
