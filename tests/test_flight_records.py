"""Independently check the public five-body results without rebuilding the game."""

import csv
import json
from collections import Counter
from hashlib import sha256
from math import isclose, isfinite

import pytest

from ambac.twin import ROOT, fleet

DIRECTORY = ROOT / "results" / "flight"
SAMPLES = dict(grid=26, held=24, practice=24, middle=26, novel=24, long=26)
POLICIES = [f"{mode}-{pace}" for mode in ("mixed", "pure", "fixed") for pace in ("normal", "fast")]


def read(key):
    return json.loads((DIRECTORY / f"{key}.json").read_text())


@pytest.fixture(scope="module")
def flight():
    return read("flight")


@pytest.fixture(scope="module")
def controls():
    return read("controls")


@pytest.fixture(scope="module")
def rows():
    with (DIRECTORY / "AMBAC-paired.csv").open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def test_same_model_controller_and_candidates(controls, flight):
    assert controls["model_sha256"] == flight["calibration_sha256"]
    assert set(controls["vehicles"]) == set(fleet.VEHICLES)
    for key, data in controls["vehicles"].items():
        assert data["urdf"] == sha256(fleet.checked(key, "urdf").read_bytes()).hexdigest()
    orbit = ROOT / "viewer" / "orbit"
    scripts = controls["controller_sha256"]
    for name, expected in scripts.items():
        assert sha256((orbit / name).read_bytes()).hexdigest() == expected, name
    for name, expected in flight["build"]["libraries_sha256"].items():
        assert scripts[f"{name}.json"] == expected


def test_request_denominators(rows):
    expected = {
        (group, key, i) for group, n in SAMPLES.items() for key in fleet.VEHICLES for i in range(n)
    }
    assert len(rows) == len(expected) == 750
    assert {(r["group"], r["vehicle"], int(r["axis_id"])) for r in rows} == expected


@pytest.mark.parametrize("group", SAMPLES)
@pytest.mark.parametrize("policy", POLICIES)
def test_first_choices_and_settled_times(flight, rows, group, policy):
    runs = [r for r in rows if r["group"] == group]
    record = flight["turns"][group]["fleet"][policy]
    prefix = policy.replace("-", "_") + "_"
    assert len(runs) == record["attempts"]
    assert Counter(r[prefix + "first_solver"] for r in runs) == record["first_solver"]
    settled = 0
    for row in runs:
        if policy.startswith("pure"):
            assert float(row[prefix + "propellant_kg"]) == 0
        value = row[prefix + "settled_s"]
        if not value:
            continue
        settled += 1
        t = float(value)
        assert isfinite(t) and 0 < t <= float(row["window_s"]) - 0.5
        assert isclose(t * 120, round(t * 120), abs_tol=1e-7)
        assert float(row[prefix + "peak_m"]) <= 0.5 + 1e-9
        assert float(row[prefix + "final_m_s"]) <= 0.05 + 1e-9
        assert row[prefix + "first_solver"] != "below_onset"
    assert settled == record["settled"]


def test_release_and_in_flight_corrections(controls):
    assert not controls["failures"]
    assert controls["geometry"]["contacts"] == 0
    slow = controls["low"]
    assert slow["attempted"] == slow["completed"] == 170
    fast = controls["high"]
    tested = fast["attempted"] - fast["below_speed_threshold"] - fast["already_quiet"]
    assert fast["spin"]["attempted"] == fast["spin"]["completed"] == tested > 0
    assert fast["max_dv_m_s"] < 1e-8 and fast["max_path_error_m"] < 1e-8
    test = controls["sweeps"]["holdout"]
    assert test["current"]["attempted"] == test["reference"]["attempted"] == 320
    assert test["paired"] + test["gained"] == test["current"]["completed"]
    assert test["paired"] + test["lost"] == test["reference"]["completed"]
    assert test["current"]["mean_longest_pause_s"] < test["reference"]["mean_longest_pause_s"]
    assert test["current"]["continued"] > 0
    for v in controls["vehicles"].values():
        for case in v["preparation"]:
            assert case["result"] == "primed" and case["total"] > case["onset"] > 0
