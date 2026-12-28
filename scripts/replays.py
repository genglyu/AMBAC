"""Rebuild the special standalone viewers from recorded samples after npm run build."""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def build():
    from ambac.spatial_export import RESULTS, standalone

    for name in ("route", "feedback", "divert"):
        p = RESULTS / name
        standalone(json.loads((p / "replay.json").read_text()), p / "index.html")


if __name__ == "__main__":
    build()
