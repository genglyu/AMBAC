"""Build the offline companion from the same readouts and illustrated views as the paper."""

import json
import subprocess
from base64 import b64encode
from pathlib import Path

from scripts.conference.atlas_data import ORDER, collect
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
    text = (HERE / "sheet.html").read_text()
    items = {
        "STYLE": (HERE / "style.css").read_text(),
        "VIEW": (HERE / "view.js").read_text(),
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
