"""Offline consistency checks on the conference timeline and sampled replay inputs."""
# ruff: noqa: E402

import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("playwright.sync_api", reason="Install requirements-dev.txt")

from scripts.documentary.edit import CHAPTERS, FPS, OUTPUT, PROJECT, scheduled, sections, xml
from scripts.documentary.finish import subtitles
from scripts.documentary.speech import parse


def test_timeline(tmp_path):
    shots = scheduled()
    dest = tmp_path / "movie.mlt"
    xml(shots, dest)
    assert dest.read_bytes() == PROJECT.read_bytes()
    timeline = ET.parse(PROJECT).getroot()
    length = sum(s["frames"] for s in shots)
    assert len(sections(shots)) == len(CHAPTERS)
    assert int(timeline.find("tractor").get("out")) == length - 1
    clips = {
        s.get("id"): s.find("property[@name='resource']").text
        for tag in ("producer", "chain")
        for s in timeline.findall(tag)
    }
    for i, (folder, ext) in enumerate([("audio", "wav"), ("media", "mp4"), ("titles", "png")]):
        entries = timeline.findall(f"playlist[@id='playlist{i}']/entry")
        assert len(entries) == len(shots)
        for shot, cut in zip(shots, entries, strict=True):
            assert clips[cut.get("producer")] == f"{folder}/{shot['id']}.{ext}"
            assert int(cut.get("out")) - int(cut.get("in")) + 1 == shot["frames"]


def test_external_captions():
    cues = iter(subtitles())
    for shot, part in zip(scheduled(), parse(), strict=True):
        assert shot["id"] == part["id"] and part["title"] == shot["title"]
        for offset, line in zip(shot["voice"], part["lines"], strict=True):
            for i, fragment in enumerate(line["display"].split("|")):
                start, stop, text = next(cues)
                assert fragment.strip().strip("，。") == text
                if i == 0:
                    assert abs(start - (shot["at"] / FPS + offset)) < 0.002
                assert start < stop < (shot["at"] + shot["frames"]) / FPS
    assert next(cues, None) is None


@pytest.mark.parametrize("key", ["rx78", "zaku", "oggo", "zeong", "ball"])
def test_replay_is_numeric_and_matches_assets(key):
    d = json.loads((OUTPUT / "replay" / (key + ".json")).read_text())
    path = Path("assets/test-MS-models") / d["member"]
    assert path.is_file() and path.suffix == ".glb"
    parts = d["latest"]["film"]
    if key in ("rx78", "zaku"):
        parts.update(json.loads((OUTPUT / "replay" / f"surface-{key}.json").read_text()))
    for z in parts.values():
        assert np.min(np.diff(z["t"])) > 0
        assert len(z["t"]) == len(z["q"]) == len(z["base"])
        np.testing.assert_allclose(np.linalg.norm(z["base"], axis=1), 1.0, atol=1.0e-6)
        assert np.isfinite(z["q"]).all()
        if "mouths" in z:
            assert len(z["mouths"]) == len(z["ids"]) == len(z["aim"])
