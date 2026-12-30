"""Read back the published edit lists and verify the two cuts independently of the voice cache."""

import argparse
from pathlib import Path

from ambac.twin.control.gate import digest, file_digest
from scripts.conference import edition
from scripts.conference.media import OUT, WORK, pack, read

HERE = Path(__file__).resolve().parent
EDITS = OUT / "data/edit.json"


def program(brief, edits):
    if not brief:
        return edits["feature"], edition.LABELS
    take = {row["id"]: row for row in edits["feature"] + edits["short"]}
    return [take[tag] for tag in edition.BRIEF], edition.LABELS[:5] + [edition.LABELS[-1]]


def validate(record, cuts, layout):
    """Reject gaps, duplicate shot IDs, stale manifests and missing sources."""
    if (
        record["schema"] != "ambac.movie/1"
        or record["frames"] != layout["frames"]
        or record["fps"] != layout["fps"]
        or record["renderer"] != file_digest(HERE / "film.py")
        or record["chapters"] != layout["chapters"]
        or record["captions"] != len(layout["subtitles"])
        or record["rate_hz"] != 48000
        or record["channels"] != 2
        or abs(record["audio_s"] - layout["frames"] / layout["fps"]) > 1024 / 48000
        or not abs(record["loudness"]["input_i"] + 16) < 0.6
        or not record["loudness"]["input_tp"] <= -1
    ):
        raise ValueError("Film metadata mismatch")
    inputs = set()
    frame = 0
    for cut, shot in zip(cuts, record["shots"], strict=True):
        if (
            cut["id"] != shot["id"]
            or digest(cut) != shot["cue"]
            or shot["start"] != frame
            or shot["stop"] != frame + cut["frames"]
            or cut["frames"] < 1
            or "/camera.js" not in shot["sources"]
            or not 0.98 < shot["correlation"] <= 1.0
        ):
            raise ValueError("Invalid shot " + cut["id"])
        inputs.update(shot["sources"])
        frame = shot["stop"]
    if frame != layout["frames"] or inputs != set(record["inputs"]):
        raise ValueError("Incomplete coverage")


def check(brief, edits, *, movie=False, assets=False):
    name = "AMBAC-short" if brief else "AMBAC"
    cuts, labels = program(brief, edits)
    layout = edition.sequence(cuts, labels)
    meta = read(OUT / (name + ".json"))
    validate(meta, cuts, layout)
    files = {name + ext for ext in (".md", ".vtt", ".srt", ".mp4")}
    if set(meta["files"]) != files:
        raise ValueError("Missing export")
    for filename, proof in meta["files"].items():
        if filename.endswith(".mp4") and not movie:
            continue
        p = OUT / filename
        if proof != dict(bytes=p.stat().st_size, sha256=file_digest(p)):
            raise ValueError("Changed file " + filename)
    for ext, expected in [
        (".md", edition.text_script(meta["title"], layout, cuts)),
        (".vtt", edition.captions(layout, True)),
        (".srt", edition.captions(layout, False)),
    ]:
        if (OUT / (name + ext)).read_text() != expected:
            raise ValueError("Changed cue sheet " + ext)
    if assets:
        from scripts.conference.film import inventory

        if meta["inputs"] != inventory(list(meta["inputs"])):
            raise ValueError("The film contains other inputs")
    if movie:
        from scripts.conference.delivery import check_clocks

        for k, v in check_clocks(OUT / (name + ".mp4"), layout).items():
            if meta[k] != v:
                raise ValueError("Invalid clock " + k)
    return layout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--publish", action="store_true", help="Save verified cut lists from the local edit"
    )
    parser.add_argument(
        "--movies", action="store_true", help="Read the MP4s and check every packet timestamp"
    )
    parser.add_argument(
        "--assets", action="store_true", help="Rebuild the browser bundle and rehash all inputs"
    )
    a = parser.parse_args()
    if a.assets or a.publish:
        from scripts.conference.camera import bundle

        bundle()
    edits = (
        dict(feature=read(WORK / "cuts.json"), short=read(WORK / "brief.json"))
        if a.publish
        else read(EDITS)
    )
    for brief in (False, True):
        layout = check(brief, edits, movie=a.movies or a.publish, assets=a.assets or a.publish)
        print(
            "short" if brief else "feature",
            layout["frames"],
            len(layout["chapters"]),
            len(layout["subtitles"]),
        )
    if a.publish:
        pack(EDITS, edits)


if __name__ == "__main__":
    main()
