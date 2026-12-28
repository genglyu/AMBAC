"""Render the verified trajectories with the offline viewer. Requires Chrome."""

import argparse
import base64
import hashlib
import subprocess
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from time import perf_counter

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results" / "twin"


def render(
    width,
    rate,
    preview=None,
    equipment=False,
    operations=False,
    compare=False,
    frame_cache=None,
    workers=1,
    part_index=None,
):
    """With an optional cache, retain complete frames across interrupted renders."""
    if workers < 1 or width < 16 or width % 16 or rate < 1:
        raise ValueError("Use a positive frame rate, worker count, and width divisible by 16")
    if frame_cache is None and workers != 1:
        raise ValueError("Parallel rendering needs --frame-cache")
    if sum((equipment, operations, compare)) > 1:
        raise ValueError("Choose one film")
    stem = "operations" if operations else "equipment" if equipment else "flight"
    viewer = "operations" if compare else stem
    if compare:
        stem = "comparison"
    html = OUT / ("index.html" if viewer == "flight" else viewer + ".html")
    cache = None
    if frame_cache is not None:
        fingerprint = hashlib.sha256(html.read_bytes()).hexdigest()[:18]
        cache = frame_cache / f"{stem}-{width}-{rate}-{fingerprint}"
        cache.mkdir(exist_ok=True, parents=True)
        if part_index is None and workers > 1 and not preview:
            with ProcessPoolExecutor(workers) as pool:
                jobs = [
                    pool.submit(
                        render,
                        width,
                        rate,
                        None,
                        equipment,
                        operations,
                        compare,
                        frame_cache,
                        workers,
                        k,
                    )
                    for k in range(workers)
                ]
                for job in jobs:
                    job.result()
    t = perf_counter()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(
            channel="chrome", args=["--no-sandbox", "--enable-unsafe-swiftshader"]
        )
        page = browser.new_page(viewport={"width": 1280, "height": 720})
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)[:100]))
        page.goto(html.as_uri())
        page.wait_for_function(
            "!!window.opLab"
            if viewer == "operations"
            else "!!window.payloadLab"
            if equipment
            else "window.ready===true"
        )
        if viewer == "operations":
            page.evaluate("window.lab=window.opLab; true")
        if equipment:
            page.evaluate("window.lab=window.payloadLab; true")
        chapters = page.evaluate(
            "async ([w,k])=>{window.movie=await lab[k](lab,w,w*9/16);return movie.chapters}",
            [width, "compare" if compare else "prepare"],
        )

        def frame(i, t):
            raw = page.evaluate("([i,t])=>movie.make(i,t)", [i, t])
            if errors:
                raise ArithmeticError(errors)
            return base64.b64decode(raw)

        def get_frame(i, j, seconds, n):
            out = cache / f"{i:02}-{j:06}.jpg" if cache is not None else None
            if out and out.exists():
                data = out.read_bytes()
                if data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9"):
                    return data
            data = frame(i, j * seconds / n)
            if out:
                tmp = out.with_suffix(".partial")
                tmp.write_bytes(data)
                tmp.replace(out)
            return data

        if part_index is not None:
            for i, (name, seconds, *_) in enumerate(chapters):
                n = round(rate * seconds)
                page.evaluate("i=>movie.setup(i)", i)
                for j in range(part_index, n, workers):
                    get_frame(i, j, seconds, n)
                    if (j // workers) % 50 == 0:
                        print(name, part_index, j, n, round(perf_counter() - t, 2), flush=True)
            browser.close()
            return

        if preview:
            preview.mkdir(exist_ok=True, parents=True)
            for i, (_, s, *_) in enumerate(chapters):
                page.evaluate("i=>movie.setup(i)", i)
                for j, x in enumerate(
                    (0.03, 0.31, 0.41, 0.62, 0.88, 0.985) if compare else (0.25, 0.59)
                ):
                    (preview / f"still{i}_{j}.jpg").write_bytes(frame(i, x * s))
            browser.close()
            return
        dest = OUT / (stem + ".mp4")
        part = dest.with_suffix(".rendering.mp4")
        cmd = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel",
            "error",
            "-y",
            "-f",
            "image2pipe",
            "-vcodec",
            "mjpeg",
            "-framerate",
            str(rate),
            "-i",
            "-",
            "-vf",
            "scale=in_range=full:out_range=tv:in_color_matrix=bt601:out_color_matrix=bt709,format=yuv420p",
            "-an",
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
            str(part),
        ]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
            for i, (name, seconds, *_) in enumerate(chapters):
                page.evaluate("i=>movie.setup(i)", i)
                n = round(seconds * rate)
                for j in range(n):
                    data = get_frame(i, j, seconds, n)
                    proc.stdin.write(data)
                    if i == 0 and j == n // 2:
                        (OUT / ("preview.jpg" if stem == "flight" else stem + ".jpg")).write_bytes(data)
                    if j % 100 == 0 or j == n - 1:
                        print(i, name, j + 1, n, round(perf_counter() - t, 2), flush=True)
            proc.stdin.close()
            if proc.wait():
                raise RuntimeError("Encoding failed")
            part.replace(dest)
        browser.close()


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("--width", type=int, default=1600)
    a.add_argument("--rate", type=int, default=25)
    a.add_argument("--preview", type=Path)
    a.add_argument("--equipment", action="store_true")
    a.add_argument("--operations", action="store_true")
    a.add_argument("--compare", action="store_true")
    a.add_argument("--frame-cache", type=Path, help="Retain JPEG frames for resuming interrupted runs")
    a.add_argument("--workers", type=int, default=1, help="Parallel renderers, requires --frame-cache")
    opts = a.parse_args()
    render(
        opts.width,
        opts.rate,
        opts.preview,
        opts.equipment,
        opts.operations,
        opts.compare,
        opts.frame_cache,
        opts.workers,
    )
