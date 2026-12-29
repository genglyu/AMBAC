"""No interpolation between verified cutoffs. Check the offline figure against both integration steps."""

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
