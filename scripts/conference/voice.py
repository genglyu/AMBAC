"""Mandarin motion-picture narration from short, annotated, local speech takes."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.io import wavfile

from scripts.conference.media import WORK, pack, read
from scripts.documentary import speech

SHEET = Path(__file__).with_name("commentary.txt")
CACHE = WORK / "sentences"
AUDIO = WORK / "audio"
SR, FPS, N = speech.SR, 30, speech.SR // 30
SPEED = 1.17
SID = 94


def config():
    speech.TRANSCRIPT = SHEET
    speech.CACHE = CACHE
    speech.SPEED = SPEED
    speech.SID = SID


def setup():
    config()
    speech.start()


def prepare():
    config()
    return speech.parse()


def record(scenes, workers):
    CACHE.mkdir(parents=True, exist_ok=True)
    lines = [line for c in scenes for line in c["lines"]]
    missing = [
        l
        for l in lines
        if not all((CACHE / (speech.audio_key(l) + x)).is_file() for x in (".json", ".wav"))
    ]
    print(len(missing), "of", len(lines), "voice lines to synthesize", flush=True)
    if not missing:
        return
    with ProcessPoolExecutor(workers, initializer=setup) as pool:
        for i, key in enumerate(pool.map(speech.synth, missing), 1):
            if i % 8 == 0 or i == len(missing):
                print(i, "of", len(missing), key, flush=True)


def assemble(scenes, name_stem="cuts"):
    AUDIO.mkdir(parents=True, exist_ok=True)
    checks = []
    cuts = []
    for section in scenes:
        name = section["id"]
        head = 0.60
        tail = 0.88
        gap = 0.37
        sounds = []
        starts = []
        captions = []

        def silence(s, sounds=sounds):
            sounds.append(np.zeros(round(SR * s), np.int16))

        silence(head)
        for k, line in enumerate(section["lines"]):
            key = speech.audio_key(line)
            f = CACHE / (key + ".wav")
            rate, samples = wavfile.read(f)
            info = read(f.with_suffix(".json"))
            if rate != SR or samples.shape != (info["samples"],):
                raise ValueError("Different waveform format or length")
            cues, length, score = speech.align(line, info)
            checks.append([round(score, 4), name, k, round(length, 3), line["voice"], info["text"]])
            at = sum(map(len, sounds)) / SR
            starts.append(at)
            for j, (s, txt) in enumerate(cues):
                end = cues[j + 1][0] - 0.025 if j + 1 < len(cues) else length + 0.13
                captions.append((at + s, at + end, txt))
            sounds.append(samples)
            silence(gap if k + 1 < len(section["lines"]) else tail)
        pcm = np.concatenate(sounds)
        pad = (-len(pcm)) % N
        pcm = np.pad(pcm, (0, pad))
        frames = len(pcm) // N
        wavfile.write(AUDIO / (name + ".wav"), SR, pcm)
        item = dict(
            id=name,
            title=section["title"],
            chapter=section["chapter"],
            frames=frames,
            voice=starts,
            captions=captions,
        )
        cuts.append(item)
        print(f"{name:15s} {frames / FPS:5.1f}", *[round(x, 1) for x in starts])
    pack(WORK / (name_stem + ".json"), cuts)
    (WORK / ("recognition.tsv" if name_stem == "cuts" else name_stem + "-recognition.tsv")).write_text(
        "".join("\t".join(map(str, x)) + "\n" for x in sorted(checks))
    )
    score = np.mean([q[0] for q in checks])
    print(f"{len(cuts)} cuts, {sum(r['frames'] for r in cuts) / FPS:.2f} s, mean ASR {score:.4f}")
    for c in cuts:
        for start, end, txt in c["captions"]:
            if end - start < 0.98 or len(txt) / (end - start) > 8 or len(txt) > 27:
                print("Check", c["id"], round(start, 3), round(end - start, 3), txt)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=3)
    p.add_argument("--read", action="store_true", help="Assemble cached lines without synthesis")
    args = p.parse_args()
    scenes = prepare()
    speech.TRANSCRIPT = SHEET.with_name("brief.txt")
    final = speech.parse()
    if not args.read:
        record(scenes + final, args.workers)
    assemble(scenes)
    assemble(final, "brief")


if __name__ == "__main__":
    main()
