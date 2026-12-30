"""Render individual 1080p shots from measured motion, with Chinese open captions."""

import argparse
import json
import os
import subprocess
from pathlib import Path
from time import perf_counter

from ambac.twin.control.gate import digest, file_digest
from scripts.conference.camera import HERE, WEB, bundle, decode, routes, source_file, studio
from scripts.conference.media import WORK, pack, read

FPS = 30
SEGMENTS = WORK / "shots"


def info(path: Path):
    report = subprocess.check_output(
        ["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_streams", "-of", "json", path]
    )
    return json.loads(report)["streams"][0]


def verify(path, frames):
    r = info(path)
    if (
        r["codec_name"] != "h264"
        or r["width"] != 1920
        or r["height"] != 1080
        or r["pix_fmt"] != "yuv420p"
        or int(r["nb_frames"]) != frames
        or r["r_frame_rate"] != "30/1"
        or r["color_space"] != "bt709"
    ):
        raise ValueError(f"Invalid video or frame count: {path}")


def encode(dest):
    return [
        "ffmpeg",
        "-v",
        "error",
        "-y",
        "-threads",
        "2",
        "-f",
        "image2pipe",
        "-framerate",
        str(FPS),
        "-vcodec",
        "mjpeg",
        "-i",
        "pipe:0",
        "-an",
        "-filter_threads",
        "2",
        "-vf",
        "scale=in_range=pc:out_range=tv:in_color_matrix=bt601:out_color_matrix=bt709,format=yuv420p",
        "-colorspace",
        "bt709",
        "-color_primaries",
        "bt709",
        "-color_trc",
        "bt709",
        "-color_range",
        "tv",
        "-c:v",
        "libx264",
        "-profile:v",
        "high",
        "-threads",
        os.environ.get("AMBAC_H264_THREADS", "5"),
        "-preset",
        "medium",
        "-crf",
        "14",
        "-g",
        "60",
        "-video_track_timescale",
        "90000",
        "-movflags",
        "+faststart",
        dest,
    ]


def image(page, index):
    return decode(page.evaluate("(frame)=>window.shot({cut:window.cut,frame})", index))


def inventory(resources):
    inputs = routes()
    return {p: file_digest(source_file(p, inputs)) for p in sorted(set(resources))}


def matches(cut, record, dst, code):
    return (
        record.get("bundle") == code
        and record.get("id") == cut["id"]
        and record.get("cue") == digest(cut)
        and record.get("renderer") == file_digest(HERE / "film.py")
        and record.get("frames") == cut["frames"]
        and record.get("fps") == FPS
        and record.get("sha256") == file_digest(dst)
        and "/camera.js" in record.get("resources", [])
        and record.get("inputs") == inventory(record["resources"])
    )


def render(cut, *, code, again=False, screen=0):
    key = cut["id"]
    dst = SEGMENTS / (key + ".mp4")
    doc = dst.with_suffix(".json")
    if not screen and not again and doc.is_file() and dst.is_file():
        record = read(doc)
        if matches(cut, record, dst, code):
            verify(dst, cut["frames"])
            print("Checked", key, flush=True)
            return
    start = perf_counter()
    pending = dst.with_suffix(".pending.mp4")
    with studio() as page:
        page.evaluate("c=>{window.cut=c}", cut)
        if screen:
            root = WORK / "screen"
            root.mkdir(exist_ok=True)
            for i in range(screen):
                t = int((i + 0.5) * cut["frames"] / screen)
                (root / f"proof-{key}-{i}.jpg").write_bytes(image(page, t))
            return
        if file_digest(WEB / "camera.js") != code:
            raise RuntimeError("Source changed during rendering")
        with subprocess.Popen(encode(pending), stdin=subprocess.PIPE) as stream:
            try:
                for k in range(cut["frames"]):
                    data = image(page, k)
                    stream.stdin.write(data)
                    if (k + 1) % 300 == 0:
                        print(
                            key,
                            k + 1,
                            cut["frames"],
                            round((k + 1) / (perf_counter() - start), 2),
                            "fps",
                            flush=True,
                        )
                stream.stdin.close()
            except BaseException:
                stream.kill()
                raise
            if stream.wait() != 0:
                raise RuntimeError(f"Encoding failed for {key}")
        resources = page.evaluate(
            "performance.getEntriesByType('resource').map(x=>new URL(x.name).pathname)"
        )
        device = page.evaluate("window.device")
    inputs = inventory(resources)
    if inputs.get("/camera.js") != code:
        raise RuntimeError("Source changed before the end of a shot")
    verify(pending, cut["frames"])
    pending.replace(dst)
    pack(
        doc,
        dict(
            id=key,
            frames=cut["frames"],
            fps=FPS,
            cue=digest(cut),
            device=device,
            bundle=code,
            renderer=file_digest(HERE / "film.py"),
            resources=resources,
            inputs=inputs,
            sha256=file_digest(dst),
        ),
    )
    print(key, "done", round(perf_counter() - start, 2), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("ids", nargs="*")
    p.add_argument(
        "--again", action="store_true", help="Regenerate after a change in scene code or data"
    )
    p.add_argument("--screen", type=int, default=0)
    args = p.parse_args()
    cuts = {r["id"]: r for f in ("cuts.json", "brief.json") for r in read(WORK / f)}
    SEGMENTS.mkdir(exist_ok=True, parents=True)
    bundle()
    code = file_digest(WEB / "camera.js")
    for key in args.ids or cuts:
        render(cuts[key], code=code, again=args.again, screen=args.screen)


if __name__ == "__main__":
    main()
