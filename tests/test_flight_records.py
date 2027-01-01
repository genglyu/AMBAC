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


def test_every_sweep_settles(controls):
    assert not controls["failures"]


def test_every_active_high_speed_release_despins(controls):
    fast = controls["high"]
    tested = fast["attempted"] - fast["below_speed_threshold"] - fast["already_quiet"]
    assert fast["spin"]["attempted"] == fast["spin"]["completed"] == tested > 0


def test_every_follow_up_completes(controls):
    follow = controls["follow_through"]
    assert follow["completed"] == follow["attempted"] == 128


def test_release_and_in_flight_corrections(controls):
    # Keep accounting and physics independently testable even with missed targets.
    assert controls["geometry"]["contacts"] == 0
    slow = controls["low"]
    assert slow["attempted"] == slow["completed"] == 170
    fast = controls["high"]
    tested = fast["attempted"] - fast["below_speed_threshold"] - fast["already_quiet"]
    assert fast["attempted"] == 368
    assert fast["spin"]["attempted"] == tested > 0
    assert fast["spin"]["completed"] + len(controls["spin_timeouts"]) == tested
    follow = controls["follow_through"]
    assert follow["attempted"] == follow["completed"] + len(controls["follow_timeouts"]) == 128
    assert all(r["elapsed"] is None for r in controls["follow_timeouts"])
    for key, row in controls["vehicles"].items():
        for group, ledger in (
            (row["high"]["spin"], "spin_timeouts"),
            (row["after_spin"], "follow_timeouts"),
        ):
            missing = sum(r["vehicle"] == key for r in controls[ledger])
            assert group["attempted"] - group["completed"] == missing
        assert len(row["sight"]) == 6 and all(r["gain"] > 0 for r in row["sight"])
    for name, group in controls["sweeps"].items():
        missed = [r for r in controls["failures"] if r["group"] == name]
        assert all(r["settled"] is None and r["safe"] for r in missed)
        data = group["current"]
        assert data["unsafe"] == data["overloads"] == 0
        assert data["completed"] + len(missed) == data["attempted"]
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


def test_practiced_acceleration_uses_current_sources_and_holds_out_heading(flight):
    """A successful lookup alone cannot certify a direction."""
    from itertools import product

    orbit = ROOT / "viewer/orbit"
    bank = json.loads((orbit / "actions.json").read_text())
    assert bank["fleet"] == sha256((ROOT / "models/fleet.json").read_bytes()).hexdigest()
    assert bank["recipes"] == sha256((orbit / "recipes.json").read_bytes()).hexdigest()
    evidence = flight["actions"]
    assert evidence["reader_sha256"] == bank["reader"]
    assert evidence["reviews_sha256"] == bank["reviews"]
    assert evidence["velocity_m_s"] == [-7, 5, 2.5] and evidence["rotation_rad"] > 0
    assert set(bank["vehicles"]) == set(evidence["vehicles"]) == set(fleet.VEHICLES)
    directions = {
        mode + ",".join(map(str, v)) for mode in "=+" for v in product((-1, 0, 1), repeat=3) if any(v)
    }
    assert len(directions) == 52
    total = Counter()
    seeds = json.loads((orbit / "recipes.json").read_text())
    for key, result in evidence["vehicles"].items():
        registry = bank["vehicles"][key]["actions"]
        measured = result["measured"]
        assert len(measured) == len(registry) == result["requested"] + result["projected"]
        assert set(registry) == {r["key"] for r in measured}
        assert set(result["missing"]) == directions - set(registry)
        assert len(result["missing"]) + len(registry) == 52
        for r in measured:
            item = registry[r["key"]]
            assert r["task"] == item["task"]
            assert r["along"] > 0 and 0 < r["onset"] <= 12 and 0 < r["t90"] <= 12
            assert r["spin"] < 0.2
            assert len(item["measured"]) == 2
            for context in item["measured"]:
                assert context["axial"] > 0 and context["onset"] > 0 and context["t90"] > 0
                assert context["drift"] <= (0.2 if item["task"] == "requested" else 2)
            if "seed" in item:
                axis, index = item["seed"]
                assert seeds[key]["poses"][axis][index]["sample"] == item["sample"]
            if item["task"] == "requested":
                assert r["off"] <= 0.2
            else:
                assert item["task"] == "projected" and 0.2 < r["off"] <= 2
            assert (
                0 < r["peak"] <= (3 if r["key"][0] == "+" and item["task"] == "requested" else 1) + 1e-8
            )
            total[r["task"]] += 1
    assert total == {"requested": 158, "projected": 91}


def test_measured_render_cadence_and_sustained_thrust(controls, flight):
    timings = read("timing")
    measured = timings["cadence"]
    assert measured["preview"] == timings["html_sha256"]
    assert measured["browser"] == timings["browser"]
    startup = measured["startup"]
    assert startup["model_sha256"] == controls["model_sha256"]
    assert startup["actions_sha256"] == controls["controller_sha256"]["actions.json"]
    assert startup["matched"] == sum(len(r["measured"]) for r in flight["actions"]["vehicles"].values())
    assert min(startup["live_median_ms"], startup["recall_median_ms"]) > 0
    assert measured["percentiles"] == [50, 95, 99, 100]
    for key in ("rx78", "zaku"):
        for mode in ("forward", "wlook", "wfast", "look"):
            row = measured["cases"][key + "-" + mode]
            assert row["ticks"] >= 12 * 120 and 0 <= row["slow_frames"] <= row["frames"]
            assert row["frame_ms"] == sorted(row["frame_ms"]) and row["frame_ms"][0] > 0
        thrust = measured["sustained"][key]
        assert not thrust["faults"] and not thrust["violations"]
        speeds = thrust["speed_m_s"]
        assert len(speeds) == 20 and all(speeds[i] > speeds[i - 1] for i in range(6, 20))


def test_transition_evidence_and_separate_fit_counts(controls):
    """A library name in the first choice does not prove a fit was avoided."""
    from itertools import combinations

    from scripts.study.action_reuse import SCRIPT, summarize

    book = json.loads((ROOT / "viewer/orbit/actions.json").read_bytes())
    data = read("reuse")
    assert data["transition_reviews"] == book["transition_reviews"]
    assert data["script_sha256"] == sha256(SCRIPT.read_bytes()).hexdigest()
    assert data["model"] == controls["model_sha256"]
    assert data["sources"] == controls["controller_sha256"]
    assert data["geometry"] == dict(paths=12, frames=70920, contacts=0)
    assert (data["press_s"], data["coast_s"], data["dt_s"]) == (8, 0.25, 1 / 120)
    assert data["groups"] == summarize(data["rows"])
    counts = Counter()
    for vehicle in book["vehicles"].values():
        for bucket in vehicle["links"].values():
            for first, other in combinations(bucket, 2):
                assert any(
                    abs(a - b) > 2e-6 for a, b in zip(first["start"], other["start"], strict=True)
                )
            for action in bucket:
                task = action["task"]
                counts[task] += 1
                assert all(isfinite(v) for v in action["start"])
                for sample, window in zip(action["measured"], (9, 11), strict=True):
                    assert 0 < sample["onset"] <= window and 0 < sample["t90"] <= window
                    assert sample["axial"] > 0 and sample["gain"] > 0
                    assert 0 <= sample["drift"] <= (0.2 if task == "requested" else 2)
    assert counts == {"requested": 94, "projected": 41}
    online, starts, links = (data["groups"][k] for k in ("online", "starts", "links"))
    assert online["direct"] == starts["transitions"] == 0
    assert links["direct"] - links["transitions"] == starts["direct"] == 10
    assert links["fitted"] < starts["fitted"] <= online["fitted"]
    assert links["direct"] + links["resumed"] > links["segments"] / 2
    assert links["within"] >= starts["within"] and links["positive"] >= starts["positive"]
    for r in data["rows"]:
        if not r["retrieved"]:
            continue
        assert 0 < r["onset_s"] <= data["press_s"] and r["gain"] > 0
        assert r["within"] == (r["source"] == "practiced")
        field = "links" if r["handoff"] else "actions"
        assert r["retrieved"] in book["vehicles"][r["key"]][field]
