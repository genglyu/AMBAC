"""Build the offline companion from the same readouts and illustrated views as the paper."""

import json
import subprocess
import tempfile
from base64 import b64encode
from pathlib import Path

from scripts.conference import selection
from scripts.conference.atlas_data import ORDER, collect, to_csv
from scripts.conference.media import OUT, WORK, read

HERE = Path(__file__).resolve().parent / "atlas"


def portrait(key):
    path = WORK / "plates/fleet" / ("peak-" + key + ".png")
    blob = subprocess.check_output(
        [
            "ffmpeg",
            "-v",
            "error",
            "-nostdin",
            "-i",
            path,
            "-vf",
            "scale=454:-2:flags=lanczos,format=yuva420p",
            "-frames:v",
            "1",
            "-quality",
            "91",
            "-c:v",
            "libwebp",
            "-f",
            "webp",
            "pipe:1",
        ]
    )
    return "data:image/webp;base64," + b64encode(blob).decode("ascii")


def build():
    index = read(OUT / "data/atlas.json")
    if index != collect():
        raise ValueError("Regenerate the data after verifying the changes")
    latest = read(selection.PATH)
    if latest != selection.collect() or latest["axes"] != index["axes"]:
        raise ValueError("Mismatched selection")
    selection.table(latest)
    downloads = {}
    with tempfile.TemporaryDirectory(dir=WORK) as d:
        for name, data, write in (("atlas", index, to_csv), ("selection", latest, selection.write_csv)):
            csv = Path(d) / (name + ".csv")
            write(data, csv)
            if csv.read_bytes() != (OUT / csv.name).read_bytes():
                raise ValueError("Stale export " + csv.name)
            downloads[name] = b64encode(csv.read_bytes()).decode("ascii")
    text = (HERE / "sheet.html").read_text()
    items = {
        "STYLE": (HERE / "style.css").read_text(),
        "VIEW": (HERE / "view.js").read_text(),
        "DIRECT": json.dumps(latest, allow_nan=False, ensure_ascii=False, separators=(",", ":")).replace(
            "<", r"\u003c"
        ),
        "CSV": json.dumps(downloads, separators=(",", ":")),
        "DATA": json.dumps(index, allow_nan=False, ensure_ascii=False, separators=(",", ":")).replace(
            "<", r"\u003c"
        ),
        "IMAGES": json.dumps({k: portrait(k) for k in ORDER}, separators=(",", ":")),
    }
    for key, src in items.items():
        token = "@" + key + "@"
        if text.count(token) != 1:
            raise ValueError(f"Missing {key}")
        text = text.replace(token, src, 1)
    dest = OUT / "atlas.html"
    dest.write_text(text)
    print(dest, len(text))


if __name__ == "__main__":
    build()
