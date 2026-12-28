"""Mux the Shotcut master, preserve separate subtitles and verify the delivery.

Run in the project root with python -m scripts.documentary.finish. This script
checks every frame for dropouts, both sides of all cuts against source frames,
and the sample alignment of each shot's decoded narration.
"""

import argparse
import hashlib
import json
import re
import subprocess
import wave

import numpy as np
from scipy.signal import correlate

from scripts.documentary.edit import EDIT, FILM, FPS, OUTPUT, WORK, scheduled, sections, streams

SOURCE = WORK / "master.mkv"
OUTPUT_MOVIE = OUTPUT / (FILM + ".mp4")
SAMPLES = 48000 // FPS


def level(path):
    result = subprocess.run(
        [
            "ffmpeg",
            "-nostdin",
            "-hide_banner",
            "-i",
            path,
            "-vn",
            "-af",
            "ebur128=peak=true:framelog=verbose",
            "-f",
            "null",
            "-",
        ],
        stderr=subprocess.PIPE,
        text=True,
        check=True,
    )
    tail = result.stderr.split("Summary:")[-1]
    if "True peak" not in tail:
        raise ValueError(tail)
    return {
        k: float(re.search(label + r":\s+([-\d.]+)", tail)[1])
        for k, label in [("LUFS", "I"), ("LRA_LU", "LRA"), ("peak_dBTP", "Peak")]
    }


def prepare(target=OUTPUT_MOVIE):
    v, a = streams(SOURCE)
    if v["codec_name"] != "h264" or a["codec_name"] != "pcm_s16le":
        raise ValueError("Unexpected project master")
    levels = level(SOURCE)
    # Preserve pauses and relative levels. No automatic ducking.
    gain = min(-16.0 - levels["LUFS"], -1.6 - levels["peak_dBTP"])
    print("Original programme", levels, "gain", gain, "dB", flush=True)
    subprocess.run(
        [
            "ffmpeg",
            "-y",
            "-nostdin",
            "-v",
            "error",
            "-i",
            SOURCE,
            "-f",
            "ffmetadata",
            "-i",
            WORK / "master.ffmeta",
            "-map",
            "0:v:0",
            "-map",
            "0:a:0",
            "-map_metadata",
            "1",
            "-map_chapters",
            "1",
            "-metadata:s:a:0",
            "language=zho",
            "-metadata:s:a:0",
            "title=中文旁白",
            "-c:v",
            "copy",
            # Matroska quantizes the 30 fps edit to milliseconds. Recover each
            # frame timestamp (including reordered B frames) on the MP4 clock.
            "-bsf:v",
            f"setts=pts=round(PTS*TB*{FPS})*1000:dts=round(DTS*TB*{FPS})*1000:"
            f"duration=1000:time_base=1/{FPS * 1000}",
            "-af",
            f"volume={gain:.2f}dB",
            "-ar",
            "48000",
            "-ac",
            "2",
            "-c:a",
            "aac",
            "-b:a",
            "192k",
            "-movflags",
            "+faststart",
            "-video_track_timescale",
            str(FPS * 1000),
            target,
        ],
        check=True,
    )


def stamp(t):
    h, m, s = map(float, t.replace(",", ".").split(":"))
    return 3600 * h + 60 * m + s


def subtitles():
    srt = (OUTPUT / "AMBAC.srt").read_text().strip()
    vtt = (OUTPUT / "AMBAC.vtt").read_text().strip()
    if vtt != "WEBVTT\n\n" + re.sub(r"(?<=\d),(?=\d{3}(?:\s|$))", ".", srt):
        raise ValueError("Caption mismatch")
    cues = []
    end = -1.0
    for j, block in enumerate(srt.split("\n\n")):
        i, t, words = block.split("\n")
        a, b = map(stamp, t.split(" --> "))
        if int(i) != j + 1 or a < end or b - a < 0.95 or len(words) > 29:
            raise ValueError((block, end))
        cues.append([a, b, words])
        end = b
    return cues


def check_audio(path, shots):
    dt = 0
    worst = 1.0
    with subprocess.Popen(
        [
            "ffmpeg",
            "-v",
            "error",
            "-nostdin",
            "-i",
            path,
            "-vn",
            "-ac",
            "1",
            "-ar",
            "48000",
            "-f",
            "s16le",
            "pipe:1",
        ],
        stdout=subprocess.PIPE,
    ) as decoder:
        for shot in shots:
            count = shot["frames"] * SAMPLES
            with wave.open(str(EDIT / "audio" / (shot["id"] + ".wav"))) as w:
                source = np.frombuffer(w.readframes(count), "<i2").astype(float)
            actual = np.frombuffer(decoder.stdout.read(2 * count), "<i2").astype(float)
            if actual.size != count:
                raise ValueError((shot["id"], count, len(actual)))
            same = float(source @ actual / np.sqrt((source @ source) * (actual @ actual)))
            # Cross-correlate the first voiced seconds of every cut.
            clip = 144000
            lag = int(correlate(actual[:clip], source[:clip], method="fft").argmax()) - (clip - 1)
            if not same > 0.98 or abs(lag) > 1:
                raise ValueError((shot["id"], same, lag))
            dt = max(dt, abs(lag))
            worst = min(worst, same)
        extra = decoder.stdout.read()
        if len(extra) > 2048 or decoder.wait():
            raise ValueError("Unexpected trailing audio or decoder failure")
    return {"max_lag_samples": dt, "min_waveform_correlation": round(worst, 6)}


THUMB = (320, 180)
FRAME_BYTES = THUMB[0] * THUMB[1]
SCALE = "scale=320:180:flags=area,format=gray"


def frames(data):
    return np.frombuffer(data, np.uint8).reshape(-1, THUMB[1], THUMB[0])


def reference(shot):
    src = EDIT / "media" / (shot["id"] + ".mp4")
    center = shot["frames"] // 2
    choose = [0, center, shot["frames"] - 1]
    # A complete source decode also catches damaged source files.
    pick = "select='" + "+".join(f"eq(n,{k})" for k in choose) + "',"
    images = frames(
        subprocess.check_output(
            [
                "ffmpeg",
                "-v",
                "error",
                "-xerror",
                "-nostdin",
                "-threads",
                "2",
                "-i",
                src,
                "-vf",
                pick + SCALE,
                "-an",
                "-fps_mode",
                "passthrough",
                "-f",
                "rawvideo",
                "pipe:1",
            ]
        )
    )
    return {shot["at"] + k: f for k, f in zip(choose, images, strict=True)}


def check_video(path, shots):
    from concurrent.futures import ThreadPoolExecutor

    refs = {}
    with ThreadPoolExecutor(max_workers=3) as pool:
        for group in pool.map(reference, shots):
            refs.update(group)
    end = sum(s["frames"] for s in shots)
    total = 0
    err = []
    dark = []
    last = None
    frozen = hold = 0
    with subprocess.Popen(
        [
            "ffmpeg",
            "-v",
            "error",
            "-xerror",
            "-nostdin",
            "-threads",
            "5",
            "-i",
            path,
            "-vf",
            SCALE,
            "-an",
            "-fps_mode",
            "passthrough",
            "-f",
            "rawvideo",
            "pipe:1",
        ],
        stdout=subprocess.PIPE,
    ) as decoder:
        while block := decoder.stdout.read(48 * FRAME_BYTES):
            for f in frames(block):
                if f.max() < 45:
                    dark.append(total)
                    if 14 < total < end - 30:
                        raise ValueError(f"Dark frame {total}")
                if last is not None:
                    hold = hold + 1 if np.array_equal(last, f) else 0
                    frozen = max(frozen, hold)
                if total in refs:
                    # Chapter labels occupy their own track in the first 10%.
                    delta = f[18:].astype(float) - refs[total][18:]
                    error = float(np.abs(delta).mean())
                    if error > 4.0:
                        raise ValueError(f"Edit mismatch at frame {total}, error {error:g}")
                    err.append(error)
                total += 1
                last = f
        if decoder.wait() or total != end or len(err) != 3 * len(shots):
            raise ValueError((total, end, len(err)))
    return dict(
        decoded_frames=total,
        frames_compared=len(err),
        max_luma_mae=round(max(err), 3),
        fade_frames=len(dark),
        longest_identical_run=frozen + 1,
    )


def validate(path=OUTPUT_MOVIE):
    shots = scheduled()
    end = sum(s["frames"] for s in shots)
    cues = subtitles()
    if cues[-1][1] > end / FPS:
        raise ValueError("Subtitles exceed programme")
    v, a = streams(path)[:2]
    if (
        v["codec_name"] != "h264"
        or v["pix_fmt"] != "yuv420p"
        or v["avg_frame_rate"] != "30/1"
        or int(v["nb_frames"]) != end
        or v["color_space"] != "bt709"
        or a["codec_name"] != "aac"
        or abs(float(a["duration"]) - end / FPS) > 0.04
    ):
        raise ValueError((v, a))
    packets = subprocess.check_output(
        [
            "ffprobe",
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "packet=pts,dts,duration",
            "-of",
            "csv=p=0",
            path,
        ]
    )
    ticks = np.fromstring(packets.replace(b"\n", b",").rstrip(b","), sep=",", dtype=np.int64).reshape(
        -1, 3
    )
    if (
        v["time_base"] != f"1/{FPS * 1000}"
        or ticks.shape[0] != end
        or not np.array_equal(np.sort(ticks[:, 0]), 1000 * np.arange(end))
        or not np.all(np.diff(ticks[:, 1]) == 1000)
        or not np.all(ticks[:, 2] == 1000)
    ):
        raise ValueError("Frame gap, duplicate or incorrect time base")
    chapters = json.loads(
        subprocess.check_output(["ffprobe", "-v", "error", "-show_chapters", "-of", "json", path])
    )["chapters"]
    for ch, (start, stop, title) in zip(chapters, sections(shots), strict=True):
        if (
            abs(float(ch["start_time"]) - start / FPS) > 0.002
            or abs(float(ch["end_time"]) - stop / FPS) > 0.002
            or title not in ch["tags"]["title"]
        ):
            raise ValueError(ch)
    loud = level(path)
    if loud["peak_dBTP"] > -0.2 or not -18 < loud["LUFS"] < -14:
        raise ValueError(loud)
    audio = check_audio(path, shots)
    print("Narration", loud, audio, flush=True)
    visual = check_video(path, shots)
    with path.open("rb") as f:
        digest = hashlib.file_digest(f, "sha256").hexdigest()
    result = dict(
        file=path.name,
        bytes=path.stat().st_size,
        sha256=digest,
        fps=FPS,
        seconds=round(end / FPS, 4),
        chapters=len(chapters),
        shots=len(shots),
        cues=len(cues),
        **visual,
        **loud,
        **audio,
    )
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--check-only", action="store_true")
    args = p.parse_args()
    if not args.check_only:
        prepare()
    result = validate()
    (OUTPUT / "delivery.json").write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")


if __name__ == "__main__":
    main()
