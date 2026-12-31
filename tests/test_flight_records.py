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


def test_braking_records_use_identical_release_states_and_separate_missing_launches(controls):
    data = read("braking")
    assert data["input"] == {
        "model": controls["model_sha256"],
        "scripts": controls["controller_sha256"],
    }
    assert not data["failures"]
    assert data["order"] == ["reference", "current"]
    group = data["scores"]["new"]
    skipped = data["excluded"]
    assert group["requests"] == 96 == group["released"] + len(skipped)
    assert group["matched"] == group["reference"] == group["current"] == group["released"]
    assert group["faster"] + group["slower"] <= group["matched"]
    for field in ("held", "first"):
        stats = group["paired"][field]
        assert stats["pairs"] == group["matched"]
        assert all(0 < t <= 65 for t in stats["mean"] + stats["maximum"])
    for r in skipped:
        assert r["reason"] == "reference_did_not_launch"
        assert r["original"]["speed"] < r["target"] <= r["source"]["speed"]
        assert "before" not in r and r["after"]["held"] > 0 and r["first"] > 0
        assert r["drift"] > 0.2 and r["angle"] < 32
    for phase in ("approach", "recovery"):
        switches = data["switches"][phase]
        assert switches["total"] == switches["passed"] == 432
        assert max(switches["rate_max"], switches["accel_max"]) <= 1 + 1e-6
    assert set(data["directions"]) == set(fleet.VEHICLES)
    for row in data["directions"].values():
        assert 0 < row["within_20_percent"] <= row["projected"] == row["requests"] == 52
        assert 0 < row["first_peak_s"] <= 20
    groups = data["position_hold"]
    assert set(groups) == {"development", "regression", "holdout"}
    assert len({g["seed"] for g in groups.values()}) == 3
    for g in groups.values():
        assert set(g["vehicles"]) == {"ball", "oggo"}
        for vehicle in g["vehicles"].values():
            assert vehicle["requests"] == vehicle["accepted"] == 50
            assert vehicle["timed"] + vehicle["in_range_throughout"] == 50
            assert 0 < vehicle["mean_s"] <= vehicle["max_s"] <= 140
            assert vehicle["over_rated_ticks"] == vehicle["faults"] == 0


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


def test_camera_and_body_are_measured_separately(controls):
    modes = {"normal", "shift_rated", "shift"}
    for key, vehicle in controls["vehicles"].items():
        data = vehicle["burst"]
        assert data["spec"] == dict(multiple=3, full_s=2, recovery_s=8)
        assert len(data["look"]) == 3 and {r["mode"] for r in data["look"]} == modes
        assert len(data["roll"]) == 6
        for action, sign in (("rollLeft", -1), ("rollRight", 1)):
            runs = {r["mode"]: r for r in data["roll"] if r["action"] == action}
            assert runs.keys() == modes
            for mode, r in runs.items():
                assert r["camera_deg_s"] == sign * (42 if mode == "normal" else 63)
                assert 0 < r["lead_deg"] <= 45 + 1e-8
                assert r["offset_m"] <= 0.5 and r["final_speed_m_s"] <= 0.05
                if r["first_45_s"] is None:
                    assert r["progress_deg"] < 45
                else:
                    assert 0 < r["first_45_s"] <= 12 and r["progress_deg"] >= 45
            if key != "oggo":
                assert runs["shift"]["first_45_s"] < min(
                    runs[m]["first_45_s"] for m in ("normal", "shift_rated")
                )
        launches = {(r["fast"], r["burst"]): r for r in vehicle["launch"]}
        assert len(launches) == 4
        assert launches[False, False]["gain"] == launches[False, True]["gain"]
        for field, phase in (("launch", "dash"), ("roll", "roll"), ("look", "turn")):
            for r in vehicle["launch"] if field == "launch" else data[field]:
                if field == "look" and r["settled_s"] is not None:
                    assert 0 < r["settled_s"] <= 17.5
                if field == "launch":
                    enabled, fast = r["burst"], r["fast"]
                else:
                    enabled, fast = r["mode"] != "shift_rated", r["mode"] != "normal"
                    assert r["peak_port"] <= (3 if enabled and fast else 1) + 1e-8
                assert enabled == ("reserve" in r)
                if enabled:
                    b = r["reserve"]
                    assert 0 <= b["remaining_s"] <= 2 and 0 <= b["maximum"] <= 3 + 1e-8
                    assert b["by_phase_s"].keys() <= ({phase} if fast else set())
                    assert isclose(sum(b["by_phase_s"].values()), b["used_s"], abs_tol=1e-8)
                    balance = b["remaining_s"] + b["used_s"] - b["recovered_s"]
                    assert isclose(balance, 2, abs_tol=1e-8)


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


def test_independent_valves_and_integrator(flight):
    dynamics = flight["independent"]["dynamics"]
    assert dynamics["trials"] == 62
    valves = dynamics["valve_checks"]
    assert 0 < valves["above_rated"] < dynamics["trials"]
    assert 1 < valves["load"] <= 3 + 1e-9
    assert 0 < valves["slew_fraction"] <= 1 + 1e-8
    assert 0 < valves["bell_tilt_deg"] <= 15 + 1e-8 and valves["firing_bell_samples"] > 0
    for split, sample in enumerate(dynamics["checks"], 1):
        assert sample["dt_s"] == 1 / (120 * split)
        assert sample["fixed_port_return_coast_dt_s"] == 1 / (480 * split)
        error = sample["max_error"]
        assert max(error["position_m"], error["velocity_m_s"]) < (1e-6 if split == 1 else 0.002)
        assert error["attitude_deg"] < (1e-6 if split == 1 else 0.01)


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
