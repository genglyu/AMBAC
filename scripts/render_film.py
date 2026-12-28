"""Render the same MuJoCo poses to a standalone, silent H.264 comparison."""

import argparse
import shutil
import subprocess
import time
from base64 import b64decode
from pathlib import Path

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]


def render(output, fps, stills, software, spatial=False):
    length = 90 if spatial else 48
    if output is None:
        output = ROOT / "results" / ("AMBAC-3D.mp4" if spatial else "AMBAC.mp4")
    output.parent.mkdir(exist_ok=True, parents=True)
    with sync_playwright() as pw:
        args = (
            ["--enable-unsafe-swiftshader"]
            if software
            else ["--enable-gpu", "--use-gl=angle", "--use-angle=vulkan", "--ignore-gpu-blocklist"]
        )
        browser = pw.chromium.launch(executable_path=shutil.which("google-chrome"), args=args)
        page = browser.new_page(viewport={"width": 1440, "height": 900})
        page.goto((ROOT / "index.html").as_uri())
        page.wait_for_function("!!window.lab?.scene")
        page.add_script_tag(path=ROOT / "viewer" / ("spatial_film.js" if spatial else "film.js"))
        if stills:
            for i, second in enumerate(
                [5.7, 23.7, 34.0, 51.0, 63.0, 73.9, 82.0, 88.2]
                if spatial
                else [4.1, 16.6, 25.6, 34.0, 43.1]
            ):
                data = page.evaluate("t=>window.film(t,'png')", second)
                (output.parent / f"shot-{i + 1}.png").write_bytes(b64decode(data))
            browser.close()
            return
        cmd = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel",
            "error",
            "-y",
            "-f",
            "image2pipe",
            "-framerate",
            str(fps),
            "-vcodec",
            "mjpeg",
            "-i",
            "-",
            "-an",
            "-vf",
            "scale=in_range=full:out_range=limited:in_color_matrix=bt601:out_color_matrix=bt709",
            "-c:v",
            "libx264",
            "-crf",
            "16",
            "-preset",
            "medium",
            "-pix_fmt",
            "yuv420p",
            "-color_primaries",
            "bt709",
            "-colorspace",
            "bt709",
            "-color_trc",
            "bt709",
            "-movflags",
            "+faststart",
            str(output),
        ]
        start = time.monotonic()
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
            last = None
            repeats = 0
            for frame in range(fps * length):
                data = page.evaluate("t=>window.film(t)", frame / fps)
                repeats = repeats + 1 if data == last else 0
                if repeats > 8:
                    raise RuntimeError("Multiple repeated frames. Retry with --software.")
                last = data
                proc.stdin.write(b64decode(data))
                if frame % (fps * 2) == 0:
                    print(
                        f"{frame / fps:.1f}/{length} s   elapsed {time.monotonic() - start:.1f} s",
                        flush=True,
                    )
            proc.stdin.close()
            if proc.wait() != 0:
                raise RuntimeError("ffmpeg encoding failed")
        browser.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fps", type=int, default=60)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--spatial", action="store_true")
    parser.add_argument("--stills", action="store_true")
    parser.add_argument("--software", action="store_true")
    options = parser.parse_args()
    render(options.output, options.fps, options.stills, options.software, options.spatial)
