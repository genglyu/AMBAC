"""Check the two Mandarin edits against their verified times, cue sheets and results."""

from copy import deepcopy

import numpy as np
import pytest

from scripts.conference import edition, screening
from scripts.conference.media import OUT, read


@pytest.mark.parametrize(
    "brief,names,frames,chapters,captions",
    [(False, 48, 35810, 11, 334), (True, 21, 15970, 9, 148)],
)
def test_delivered_edit(brief, names, frames, chapters, captions):
    layout = screening.check(brief, read(screening.EDITS))
    assert len(set(layout["order"])) == len(layout["order"]) == names
    assert layout["order"][-1] == ("finale" if brief else "close")
    assert {"coast", "costs", "blind", "regress", "joint", "best", "selection"} <= set(layout["order"])
    assert len(layout["chapters"]) == chapters
    assert len(layout["subtitles"]) == captions
    assert layout["frames"] == frames and layout["fps"] == 30
    assert all(0 <= s["start"] < s["stop"] <= frames for s in layout["subtitles"])


@pytest.mark.parametrize(
    "key,value", [("start", 1), ("correlation", 0.97), ("stop", 0), ("sources", []), ("cue", "-")]
)
def test_incomplete_or_out_of_sync_edit(key, value):
    cuts, labels = screening.program(False, read(screening.EDITS))
    record = read(OUT / "AMBAC.json")
    record["shots"][0][key] = value
    with pytest.raises(ValueError, match="Invalid shot"):
        screening.validate(record, cuts, edition.sequence(cuts, labels))


def test_captions_cannot_overlap_or_have_zero_duration():
    cuts, labels = screening.program(True, read(screening.EDITS))
    for i in (0, 1):
        alt = deepcopy(cuts)
        alt[0]["captions"][i][0] = alt[0]["captions"][0][1] - i
        with pytest.raises(ValueError, match="cue"):
            edition.sequence(alt, labels)


def test_coast_movie_retains_correct_and_early_cutoff():
    results = read(OUT / "data/coast.json")["trials"]
    for tag, cut, good in (("on-time", 0.64, True), ("early", 0.6375, False)):
        v = read(OUT / "replay" / (tag + ".json"))
        rows = [r for r in results if abs(cut - r["cut_s"]) < 1e-9]
        assert len(rows) == 2
        assert all(r["initial_error_deg"] <= 0.001 and r["passed"] is good for r in rows)
        assert v["summary"]["fault"] is not good and v["summary"]["id"] == tag
        assert v["summary"]["time"] == pytest.approx(cut)
        assert v["t"][0] == 0 and v["t"][-1] == pytest.approx(cut + 2)
        assert np.allclose(np.diff(v["t"]), 0.0025)
        assert (v["error"][-1] < 0.001) is good
        assert (v["spin"][-1] < 0.001) is good
