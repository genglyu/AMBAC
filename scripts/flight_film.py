"""Render the engineering views from the measured state archive."""

import argparse
import subprocess
from base64 import b64decode
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "results" / "origin"
VIEW = ROOT / "viewer" / "origin"
FPS = 24


def section(job):
    folder, i, preview, omni, reversal = job
    with sync_playwright() as p:
        browser = p.chromium.launch(
            channel="chrome", args=["--no-sandbox", "--enable-unsafe-swiftshader"]
        )
        page = browser.new_page(viewport={"width": 1600, "height": 900})
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto((BASE / "index.html").as_uri())
        if reversal:
            page.add_script_tag(path=VIEW / "reversal_film.js")
        elif omni:
            page.add_script_tag(path=VIEW / "omni_film.js")
        page.add_script_tag(path=VIEW / "film.js")
        seconds = page.evaluate(f"labFilm.chapters[{i}].duration")

        def sample(t):
            data = page.evaluate("a=>labFilm.frame(...a)", [i, t])
            if not page.evaluate("view.mesh==='skin'"):
                raise RuntimeError("WebGL missing")
            if errors:
                raise RuntimeError(errors[:2])
            return b64decode(data)

        if preview and reversal:
            for j, timestamp in enumerate([1.8, 8.2, 12.98, 17.5, 24, 27.1]):
                (folder / f"reversal{j}.jpg").write_bytes(sample(timestamp))
        elif preview:
            (folder / f"chapter{i}.jpg").write_bytes(
                sample(
                    ([1.6, 1.5, 2.31, 6.1, 7.33, 6.14] if omni else [1.9, 4.3, 3.4, 4.92, 6.75, 4.8])[i]
                )
            )
        else:
            cmd = [
                "ffmpeg",
                "-v",
                "error",
                "-y",
                "-f",
                "image2pipe",
                "-c:v",
                "mjpeg",
                "-r",
                str(FPS),
                "-i",
                "pipe:0",
                "-an",
                "-c:v",
                "libx264",
                "-threads",
                "3",
                "-crf",
                "16",
                "-preset",
                "fast",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(folder / f"part{i}.mp4"),
            ]
            with subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder:
                for k in range(seconds * FPS):
                    encoder.stdin.write(sample(k / FPS))
                encoder.stdin.close()
                if encoder.wait():
                    raise RuntimeError("FFmpeg encoding failed")
        browser.close()
    print(f"Completed {i + 1}/{1 if reversal else 6}", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=2)
    p.add_argument("--preview", type=Path)
    film = p.add_mutually_exclusive_group()
    film.add_argument("--omni", action="store_true")
    film.add_argument("--reversal", action="store_true")
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    count = 1 if a.reversal else 6
    a.out = a.out or BASE / (
        "AMBAC-reversal.mp4" if a.reversal else "AMBAC-omni.mp4" if a.omni else "AMBAC-flight.mp4"
    )
    with TemporaryDirectory() as tmp:
        folder = a.preview or Path(tmp)
        folder.mkdir(parents=True, exist_ok=True)
        with ProcessPoolExecutor(max_workers=a.workers) as pool:
            list(
                pool.map(
                    section, [(folder, i, bool(a.preview), a.omni, a.reversal) for i in range(count)]
                )
            )
        if a.preview:
            return
        files = folder / "clips.txt"
        files.write_text("".join(f"file 'part{i}.mp4'\n" for i in range(count)))
        subprocess.run(
            [
                "ffmpeg",
                "-v",
                "error",
                "-y",
                "-f",
                "concat",
                "-safe",
                "1",
                "-i",
                str(files),
                "-c",
                "copy",
                "-movflags",
                "+faststart",
                str(a.out),
            ],
            check=True,
        )
        print(a.out)


if __name__ == "__main__":
    main()
