"""No interpolation between verified cutoffs. Check the offline figure against both integration steps."""

import base64
import csv
import json
import re
from copy import deepcopy

import numpy as np
import pytest

from scripts.conference.atlas_data import MODES, OUT, check_pair, collect, durations, read, to_csv


def test_atlas_matches_published_records_and_its_export(tmp_path):
    x = collect()
    assert x == read(OUT / "data/atlas.json")
    page = (OUT / "atlas.html").read_text()
    assert (
        json.loads(
            re.search(r'<script id="records" type="application/json">(.+?)</script>', page).group(1)
        )
        == x
    )
    dest = tmp_path / "table.csv"
    to_csv(x, dest)
    assert dest.read_bytes() == (OUT / "atlas.csv").read_bytes()
    rows = list(csv.DictReader(dest.read_text(encoding="utf-8-sig").splitlines()))
    assert len(rows) == 780
    assert all((r["verified"] == "1") == bool(r["work_kJ"]) == (not r["reason"]) for r in rows)
    assert sum(int(r["verified"]) for r in rows if r["clock"] == "fixed") == 108 + 116 + 130
    assert sum(int(r["verified"]) for r in rows if r["clock"] == "quick") == 130 + 116 + 130
    assert all(r["kg"] == "0" for r in rows if r["mode"] == "limbs" and r["verified"] == "1")
    assert all(a == [-y for y in b] for a, b in zip(x["axes"], x["axes"][::-1], strict=True))


def test_joint_selection_and_both_downloads_match_the_published_sources():
    from scripts.conference import selection

    page = (OUT / "atlas.html").read_text()

    def unpack(name):
        tag = rf'<script id="{name}" type="application/json">(.+?)</script>'
        return json.loads(re.search(tag, page).group(1))

    revised = unpack("selection")
    assert revised == read(selection.PATH) == selection.collect()
    assert revised["axes"] == unpack("records")["axes"]
    downloads = unpack("downloads")
    assert set(downloads) == {"atlas", "selection"}
    for key, data in downloads.items():
        assert base64.b64decode(data, validate=True) == (OUT / (key + ".csv")).read_bytes()
    for vehicle in revised["vehicles"].values():
        for item in vehicle:
            choices = item["choices"]
            assert choices["allow"] == choices[choices["allow"]["mode"]]
            assert all(r is None or (type(r["ticks"]) is int and r["ticks"] > 0) for r in choices.values())


def test_deadline_envelope_and_actuator_subsets():
    a = read(OUT / "data/atlas.json")
    t = durations(a)
    assert t.shape == (5, 26, 3) and np.isinf(t).sum() == 14
    assert MODES == ("limbs", "hybrid", "jets")
    assert np.array_equal((t <= 100).sum((0, 1)), [73, 33, 44])
    assert np.array_equal((t <= 450).sum((0, 1)), [108, 116, 130])
    assert (t <= 100).sum(1).max(1).sum() == 114
    shortest = t.min(-1)
    assert [int((shortest <= i).sum()) for i in [1, 25, 99, 100, 101, 125, 144, 145, 450]] == [
        0,
        52,
        112,
        116,
        119,
        129,
        129,
        130,
        130,
    ]
    assert np.array_equal(shortest.max(1), [23, 25, 145, 109, 96])
    assert np.array_equal((shortest <= 100).sum(1), [26, 26, 20, 18, 26])
    assert a["axes"][13] == [0, 0, 1] and np.array_equal(t[2, 13], [145, 294, 174])
    assert int(((t[3, :, 1] <= 100) & (t[3, :, 2] <= 100)).sum()) == 12


@pytest.mark.parametrize(
    "key,value",
    [
        ("hold_s", 1.99),
        ("spin_deg_s", 0.0011),
        ("kg_2000", 0),
        ("time_s", 18.0),
        ("P_error_Ns", 0.0021),
        ("hold_speed", 0.00002),
    ],
)
def test_bad_coast_or_wrong_units_are_not_included(key, value):
    pair = deepcopy(read(OUT / "data/envelope.json")["results"][0]["quick"])
    ticks = round(pair[0]["time_s"] * 25)
    for which in (0, 1):
        corrupt = deepcopy(pair)
        corrupt[which][key] = value
        with pytest.raises(ValueError):
            check_pair(corrupt, ticks, limb=False)


@pytest.mark.parametrize("ticks", [0, -1, 0.01, 1.0, True, False, float("nan"), float("inf")])
def test_zero_or_malformed_duration_cannot_enter_the_tables(tmp_path, ticks):
    record = read(OUT / "data/atlas.json")
    record["vehicles"]["rx78"][0]["limbs"]["quick"]["ticks"] = ticks
    with pytest.raises(ValueError, match="clock"):
        check_pair(({}, {}), ticks, limb=True)
    with pytest.raises(ValueError, match="clock"):
        durations(record)
    with pytest.raises(ValueError, match="clock"):
        to_csv(record, tmp_path / "rejected.csv")


def test_slew_and_elapsed_are_different_measurements():
    from scripts.conference.time_labels import duration, stamp

    assert stamp(0.0) == "初态"
    assert duration(0.04) == stamp(0.04) == "0.04 s"
    assert duration(1.0e-6) == "<0.01 s"
    for value in (0, True, False, -0.1, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            duration(value)


def test_published_clock_integration_and_replay():
    from scripts.conference.duration_audit import audit, check_repeat

    assert audit() == dict(
        positive=730, missing=50, min_s=0.56, max_s=47.96, clocks=130, sequences=7, cycles=27
    )
    sample = read(OUT / "data/repeat.json")["trials"][5]
    view = read(OUT / "replay/repeat-rx78-6.json")
    assert check_repeat(sample, view) == 6
    for key, i, value in (("t", 0, 0.04), ("t", 248, 2.485), ("error", 0, 0.0), ("error", -1, 0.1)):
        changed = deepcopy(view)
        changed[key][i] = value
        with pytest.raises(ValueError):
            check_repeat(sample, changed)


@pytest.mark.parametrize("found", ["0", "1"])
def test_synthetic_zero_is_rejected_for_both_reported_and_absent_trials(tmp_path, found):
    from scripts.conference.duration_audit import check_csv

    record = read(OUT / "data/atlas.json")
    path = tmp_path / "corrupt.csv"
    with (OUT / "atlas.csv").open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    next(r for r in rows if r["verified"] == found)["duration_s"] = "0.00"
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    with pytest.raises(ValueError):
        check_csv(record, path)
