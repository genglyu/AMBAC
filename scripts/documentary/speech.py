"""Render Chinese speech locally and align user-switchable subtitle cues.

Models from sherpa-onnx reside outside the tree. Each recording has its
own cache key so wording edits do not invalidate adjacent recordings.
"""

import argparse
import difflib
import hashlib
import json
import re
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.ndimage import maximum_filter1d
from scipy.signal import butter, resample_poly, sosfiltfilt

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
WORK = ROOT / ".local-study" / "film"
OUTPUT = ROOT / "results" / "film"
AUDIO = OUTPUT / "edit" / "audio"
CACHE = WORK / "take"
sys.path.insert(0, str(WORK / "asr"))
SR = 48000
FPS = 30
N = SR // FPS
SID = 94
SPEED = 1.23
DEFAULT = "kokoro-multi-lang-v1_1"
TRANSCRIPT = HERE / "narration.txt"


def parse():
    chapters = []
    for raw in TRANSCRIPT.read_text().splitlines():
        if raw.startswith("# "):
            _, key, chapter, title = raw.split(" ", 3)
            chapters.append(dict(id=key, chapter=chapter, title=title, lines=[]))
        elif raw.strip():
            p = re.compile(r"\[([^/\]]+)/([^\]]+)\]")
            display = p.sub(lambda v: v[2], raw)
            reading = p.sub(lambda v: v[1], raw)
            if len(reading.split("|")) != len(display.split("|")) or "[" in reading:
                raise ValueError(raw)
            chapters[-1]["lines"].append(dict(voice=reading, display=display))
    assert len({c["id"] for c in chapters}) == len(chapters)
    return chapters


def start():
    global synthesizer, recognizer
    import sherpa_onnx as onnx

    p = WORK / "voice" / DEFAULT
    cfg = onnx.OfflineTtsKokoroModelConfig(
        model=str(p / "model.onnx"),
        voices=str(p / "voices.bin"),
        tokens=str(p / "tokens.txt"),
        data_dir=str(p / "espeak-ng-data"),
        lexicon=str(p / "lexicon-zh.txt") + "," + str(p / "lexicon-us-en.txt"),
        lang="zh",
    )
    synthesizer = onnx.OfflineTts(
        onnx.OfflineTtsConfig(
            model=onnx.OfflineTtsModelConfig(kokoro=cfg, num_threads=2), max_num_sentences=1
        )
    )
    m = WORK / "asr" / "sherpa-onnx-sense-voice-zh-en-ja-ko-yue-2024-07-17"
    recognizer = onnx.OfflineRecognizer.from_sense_voice(
        model=str(m / "model.int8.onnx"),
        tokens=str(m / "tokens.txt"),
        num_threads=2,
        use_itn=False,
        language="zh",
    )


def clean(wave, sr):
    z = sosfiltfilt(butter(3, 62, fs=sr, btype="high", output="sos"), wave)
    level = maximum_filter1d(np.abs(z), int(sr * 0.020))
    voiced = np.flatnonzero(level > np.max(level) * 0.006)
    if not len(voiced):
        raise RuntimeError("No active speech")
    z = z[max(0, voiced[0] - int(sr * 0.04)) : voiced[-1] + int(sr * 0.08)]
    ramp = np.linspace(0, 1, int(sr * 0.009))
    z[: len(ramp)] *= ramp
    z[-len(ramp) :] *= ramp[::-1]
    # Normalize the active speech, then apply a smooth peak limiter.
    rms = np.sqrt(np.mean(z[abs(z) > 0.02 * abs(z).max()] ** 2))
    z = 0.79 * np.tanh(z * (0.122 / rms) / 0.79)
    return resample_poly(z, SR, sr).astype("f")


def chars(text):
    return re.sub(r"[^\u3400-\u9fffA-Za-z0-9]", "", text)


def phonetic(text):
    from pypinyin import lazy_pinyin

    return lazy_pinyin(chars(text), errors=lambda x: list(x))


def audio_key(line):
    k = f"{DEFAULT}:{SID}:{SPEED}:{line['voice']}:v3"
    return hashlib.sha256(k.encode()).hexdigest()[:18]


def synth(line):
    name = audio_key(line)
    wav = CACHE / (name + ".wav")
    info = wav.with_suffix(".json")
    if not info.exists() or not wav.exists():
        sentence = line["voice"].replace("|", "")
        rec = synthesizer.generate(sentence, sid=SID, speed=SPEED)
        pcm = clean(np.asarray(rec.samples), rec.sample_rate)
        s = recognizer.create_stream()
        s.accept_waveform(16000, resample_poly(pcm, 1, 3).astype("f"))
        recognizer.decode_stream(s)
        r = s.result
        report = dict(text=r.text, t=r.timestamps, tokens=r.tokens, samples=len(pcm))
        wavfile.write(wav, SR, (pcm * 32767).round().astype(np.int16))
        info.write_text(json.dumps(report, ensure_ascii=False))
    return name


def align(line, report):
    a, b = phonetic(line["voice"]), phonetic(report["text"])
    m = difflib.SequenceMatcher(None, a, b, autojunk=False)
    pairs = [(i + x, j + x) for i, j, n in m.get_matching_blocks() for x in range(n)]
    mapping = [(0.0, 0.0)]
    ts = [t for t, v in zip(report["t"], report["tokens"], strict=True) for _ in chars(v)]
    for i, j in pairs:
        if i > 0 and j < len(ts):
            mapping.append((i, max(0, ts[j] - 0.035)))
    length = report["samples"] / SR
    mapping.append((len(a), length))
    cues = []
    count = 0
    for k, v in zip(line["voice"].split("|"), line["display"].split("|"), strict=True):
        x = np.interp(count, *zip(*mapping, strict=True))
        count += len(phonetic(k))
        cues.append([float(x), v.strip().strip("，。")])
    return cues, length, m.ratio()


def stamp(s, separator=","):
    n = round(s * 1000)
    return f"{n // 3600000:02}:{(n // 60000) % 60:02}:{(n // 1000) % 60:02}{separator}{n % 1000:03}"


def build(scenes):
    AUDIO.mkdir(parents=True, exist_ok=True)
    events = []
    cuts = []
    checks = []
    count = 0
    for scene in scenes:
        name = scene["id"]
        intro = 0.47 if not cuts or cuts[-1]["chapter"] != scene["chapter"] else 0.30
        if name == "open":
            intro = 0.63
        at = round(SR * intro)
        track = [np.zeros(at, np.int16)]
        timestamps = []
        for k, line in enumerate(scene["lines"]):
            wav = CACHE / (audio_key(line) + ".wav")
            pcm = wavfile.read(wav)[1]
            report = json.loads(wav.with_suffix(".json").read_text())
            assert len(pcm) == report["samples"]
            cues, length, score = align(line, report)
            checks.append([round(score, 4), name, k, round(length, 3), line["voice"], report["text"]])
            timestamps.append(round(at / SR, 4))
            for j, (start, phrase) in enumerate(cues):
                end = cues[j + 1][0] - 0.033 if j + 1 < len(cues) else length + 0.07
                base = count / FPS + at / SR
                events.append((base + start, base + end, phrase))
            pause = 0.24 if k + 1 < len(scene["lines"]) else 0.61
            if name == "close" and k == len(scene["lines"]) - 1:
                pause = 1.4
            blank = np.zeros(round(SR * pause), np.int16)
            at += len(pcm) + len(blank)
            track.extend((pcm, blank))
        frames = max(int(np.ceil(at / N)), {"race": 620, "credits": 340}.get(name, 0))
        track.append(np.zeros(frames * N - at, np.int16))
        total = np.concatenate(track)
        assert len(total) == frames * N
        wavfile.write(AUDIO / (name + ".wav"), SR, total)
        cuts.append(
            dict(
                id=name,
                title=scene["title"],
                chapter=scene["chapter"],
                frames=frames,
                at=count,
                voice=timestamps,
            )
        )
        count += frames
    for a, b in zip(events, events[1:], strict=False):
        assert a[0] < a[1] <= b[0], (a, b)
    (WORK / "asr.tsv").write_text("".join("\t".join(map(str, x)) + "\n" for x in sorted(checks)))
    (WORK / "cuts.json").write_text(json.dumps(cuts, ensure_ascii=False, indent=2) + "\n")
    (OUTPUT / "chapters.json").write_text(json.dumps(cuts, ensure_ascii=False, indent=2) + "\n")
    for ext, sep in (("srt", ","), ("vtt", ".")):
        s = "" if ext == "srt" else "WEBVTT\n\n"
        for i, (t0, t1, line) in enumerate(events, 1):
            s += f"{i}\n{stamp(t0, sep)} --> {stamp(t1, sep)}\n{line}\n\n"
        (OUTPUT / f"AMBAC.{ext}").write_text(s.rstrip() + "\n")
    print(
        f"{len(scenes)} scenes, {len(events)} cues, {count} frames, {count / FPS:.2f} seconds, ASR {np.mean([v[0] for v in checks]):.4f}"
    )
    for a, b, text in events:
        if b - a < 1.05 or len(text) / (b - a) > 8 or len(text) > 27:
            print("check subtitle", stamp(a), round(b - a, 2), text)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--workers", type=int, default=5)
    p.add_argument("--assemble", action="store_true")
    args = p.parse_args()
    CACHE.mkdir(parents=True, exist_ok=True)
    scenes = parse()
    if not args.assemble:
        sentences = [line for c in scenes for line in c["lines"]]
        with ProcessPoolExecutor(args.workers, initializer=start) as pool:
            for i, _key in enumerate(pool.map(synth, sentences), 1):
                if i % 10 == 0:
                    print(i, len(sentences), flush=True)
    build(scenes)
