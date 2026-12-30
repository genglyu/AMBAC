"""Assemble the reviewed footage, normalize the Mandarin track and audit the MP4."""

import argparse
import json
import subprocess
import wave

import numpy as np
from scipy.io import wavfile

from ambac.twin.control.gate import file_digest
from scripts.conference import edition, film, voice
from scripts.conference.media import OUT, WORK, pack, read
from scripts.conference.voice import FPS, SR, N

TITLE = "面向未知构型与载荷的自主学习型 AMBAC 姿态控制"
FF = ["ffmpeg", "-y", "-hide_banner", "-nostdin", "-nostats"]
PAN = "pan=stereo|c0=c0|c1=c0"
LEVEL = "loudnorm=I=-16:LRA=11:TP=-1.7"
TICKS = 90000
TICK = TICKS // FPS


def checked_pcm(cut, src):
    path = voice.AUDIO / (cut["id"] + ".wav")
    sr, pcm = wavfile.read(path)
    if sr != SR or pcm.shape != (cut["frames"] * N,) or pcm.dtype != np.int16:
        raise ValueError(f"Invalid sound layout in {path}")
    head = 0
    for t, line in zip(cut["voice"], src["lines"], strict=True):
        key = voice.speech.audio_key(line)
        rate, sound = wavfile.read(voice.CACHE / (key + ".wav"))
        start = round(t * SR)
        if (
            start < head
            or rate != SR
            or not np.max(abs(sound.astype(np.int32)))
            or np.any(pcm[head:start])
            or not np.array_equal(sound, pcm[start : start + len(sound)])
        ):
            raise ValueError(f"Unmatched recording for {key} in {path}")
        head = start + len(sound)
    if np.any(pcm[head:]):
        raise ValueError(f"Unexpected audio tail in {path}")
    return pcm, file_digest(path)


def material(folder, cuts):
    film.bundle()
    code = file_digest(film.WEB / "camera.js")
    order = ["ffconcat version 1.0"]
    src = edition.sources()
    head = 0
    shots = []
    inputs = {}
    with wave.open(str(folder / "voice.wav"), "wb") as track:
        track.setparams((1, 2, SR, 0, "NONE", "not compressed"))
        for cut in cuts:
            name = cut["id"]
            path = film.SEGMENTS / (name + ".mp4")
            rec = read(path.with_suffix(".json"))
            if not film.matches(cut, rec, path, code):
                raise ValueError(f"Stale source, picture or timing for {name}")
            film.verify(path, cut["frames"])
            audio, wav = checked_pcm(cut, src[name])
            track.writeframesraw(audio.tobytes())
            end = head + cut["frames"]
            us = round(end * 1e6 / FPS) - round(head * 1e6 / FPS)
            escaped = str(path.resolve()).replace("'", "'\\''")
            order.extend([f"file '{escaped}'", f"duration {us / 1e6:.6f}"])
            for k, v in rec["inputs"].items():
                if inputs.setdefault(k, v) != v:
                    raise ValueError(f"Two versions of {k} in one film")
            shots.append(
                dict(
                    id=name,
                    start=head,
                    stop=end,
                    cue=rec["cue"],
                    picture=rec["sha256"],
                    voice=wav,
                    sources=sorted(rec["inputs"]),
                )
            )
            head = end
            print(name, head, flush=True)
    (folder / "playlist.txt").write_text("\n".join(order) + "\n")
    return dict(shots=shots, inputs=inputs, renderer=file_digest(film.HERE / "film.py"))


def loudness(path, mono=False):
    f = (PAN + "," if mono else "") + LEVEL + ":print_format=json"
    r = subprocess.run(
        FF + ["-i", path, "-map", "0:a:0", "-af", f, "-f", "null", "-"],
        capture_output=True,
        text=True,
        check=True,
    )
    d = json.JSONDecoder().raw_decode(r.stderr[r.stderr.rindex("{") :])[0]
    keys = ["input_i", "input_lra", "input_tp", "input_thresh", "target_offset"]
    return {k: float(d[k]) for k in keys}


def mux(folder, target):
    audio = folder / "voice.wav"
    x = loudness(audio, True)
    print("Voice", x, flush=True)
    # Keep the voice dynamics intact. Loudnorm in dynamic mode rounds the
    # tail to 100 ms. Apply the measured gain, oversample only for peak control.
    with wave.open(str(audio), "rb") as track:
        n = track.getnframes()
    # Leave headroom for intersample overshoot in the final AAC decode.
    norm = (
        f"{PAN},aresample=192000,volume={-16.15 - x['input_i']:.3f}dB,"
        "alimiter=limit=0.70:level=false:latency=true,"
        f"aresample={SR},atrim=end_sample={n},asetpts=N/SR/TB"
    )
    subprocess.run(
        FF
        + [
            "-v",
            "warning",
            "-f",
            "concat",
            "-safe",
            "0",
            "-i",
            folder / "playlist.txt",
            "-i",
            audio,
            "-f",
            "ffmetadata",
            "-i",
            folder / "meta.txt",
            "-map",
            "0:v:0",
            "-map",
            "1:a:0",
            "-map_metadata",
            "2",
            "-map_chapters",
            "2",
            "-metadata:s:a:0",
            "language=zho",
            "-metadata:s:v:0",
            "language=zho",
            "-c:v",
            "copy",
            "-af",
            norm,
            "-c:a",
            "aac",
            "-b:a",
            "160k",
            "-ar",
            str(SR),
            "-video_track_timescale",
            str(TICKS),
            "-movflags",
            "+faststart",
            target,
        ],
        check=True,
    )
    return x


def probe(path, *args):
    return json.loads(subprocess.check_output(["ffprobe", "-v", "error", *args, "-of", "json", path]))


def check_clocks(path, layout):
    count = layout["frames"]
    film.verify(path, count)
    data = probe(path, "-show_streams", "-show_chapters")
    v, a = data["streams"][:2]
    if (
        v["time_base"] != f"1/{TICKS}"
        or int(v["duration_ts"]) != TICK * count
        or a["codec_name"] != "aac"
        or int(a["sample_rate"]) != SR
        or a["channels"] != 2
        or abs(float(a["start_time"])) > 1 / SR
        or abs(float(a["duration"]) - count / FPS) > 1024 / SR
    ):
        raise ValueError("Invalid audio or video timing")
    for j, (real, plan) in enumerate(zip(data["chapters"], layout["chapters"], strict=True), 1):
        if (
            real["tags"]["title"] != f"{j:02d}  {plan['title']}"
            or abs(float(real["start_time"]) - plan["start"] / FPS) > 0.0011
            or abs(float(real["end_time"]) - plan["stop"] / FPS) > 0.0011
        ):
            raise ValueError(f"Invalid chapter {real}, expected {plan}")
    packets = probe(
        path, "-select_streams", "v:0", "-show_packets", "-show_entries", "packet=pts,dts,duration"
    )["packets"]
    if sorted(p["pts"] for p in packets) != list(range(0, TICK * count, TICK)) or any(
        p["duration"] != TICK or p["dts"] != packets[0]["dts"] + i * TICK for i, p in enumerate(packets)
    ):
        raise ValueError("Nonuniform picture clock")
    return dict(
        frames=count,
        fps=FPS,
        audio_s=float(a["duration"]),
        rate_hz=SR,
        channels=a["channels"],
        chapters=layout["chapters"],
        captions=len(layout["subtitles"]),
    )


def audit(path, layout, shots, waveform):
    clocks = check_clocks(path, layout)
    print("Clocks", clocks, flush=True)
    # Decode both streams in their entirety. The mono downmix must also match
    # the expected samples with zero additional delay on every shot.
    raw = subprocess.check_output(
        FF
        + [
            "-v",
            "error",
            "-xerror",
            "-threads",
            "6",
            "-i",
            path,
            "-map",
            "0:v:0",
            "-f",
            "null",
            "/dev/null",
            "-map",
            "0:a:0",
            "-ac",
            "1",
            "-f",
            "f32le",
            "pipe:1",
        ]
    )
    measured = np.frombuffer(raw, dtype="<f4")
    _, reference = wavfile.read(waveform, mmap=True)
    if not 0 <= len(measured) - len(reference) < 1024:
        raise ValueError("AAC decode sample mismatch")
    for shot in shots:
        s = slice(shot["start"] * N, shot["stop"] * N)
        x = reference[s].astype(float)
        y = measured[s].astype(float)
        score = (x @ y) / (np.linalg.norm(x) * np.linalg.norm(y))
        if not score > 0.98:
            raise ValueError(f"Decoded voice mismatch at {shot['id']} ({score:.5f})")
        shot["correlation"] = round(float(score), 6)
    volume = loudness(path)
    print("AAC", volume, "Minimum correlation", min(s["correlation"] for s in shots), flush=True)
    if not (abs(volume["input_i"] + 16) < 0.6 and volume["input_tp"] <= -1.0):
        raise ValueError("Check integrated loudness or peak")
    return dict(**clocks, loudness=volume)


def deliver(brief):
    stem = "AMBAC-short" if brief else "AMBAC"
    folder = WORK / "masters" / stem
    folder.mkdir(exist_ok=True, parents=True)
    cuts, labels = edition.select(brief)
    layout = edition.sequence(cuts, labels)
    title = TITLE + (" · 五机比较短片" if brief else "")
    (folder / "meta.txt").write_text(edition.metadata(layout, title))
    target = folder / stem
    target.with_suffix(".md").write_text(edition.text_script(title, layout, cuts))
    for vtt, ext in [(False, ".srt"), (True, ".vtt")]:
        target.with_suffix(ext).write_text(edition.captions(layout, vtt))
    record = material(folder, cuts)
    video = target.with_suffix(".mp4")
    raw = mux(folder, video)
    final = audit(video, layout, record["shots"], folder / "voice.wav")
    outputs = [target.with_suffix(ext) for ext in (".mp4", ".srt", ".vtt", ".md")]
    pack(
        target.with_suffix(".json"),
        dict(
            schema="ambac.movie/1",
            title=title,
            **record,
            raw_loudness=raw,
            **final,
            files={f.name: dict(bytes=f.stat().st_size, sha256=file_digest(f)) for f in outputs},
        ),
    )
    OUT.mkdir(exist_ok=True, parents=True)
    for p in [*outputs, target.with_suffix(".json")]:
        p.replace(OUT / p.name)
    print(OUT / video.name, flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--brief", action="store_true", help="Assemble the short cut with its own ending")
    deliver(p.parse_args().brief)
