"""Paired fuel accounting, inertia and time controls, plus the independent analytic floor."""

from copy import deepcopy

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("casadi")

from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.economy.plant import momentum
from ambac.twin.control.gate import digest
from scripts.conference import fuel
from scripts.conference import fuel_floor as floor
from scripts.conference.media import OUT, read


@pytest.fixture(scope="module")
def trials():
    return fuel.documents()


@pytest.fixture(scope="module")
def paper():
    return fuel.build()


def test_study_includes_rejections_and_followups(paper):
    assert paper["count"] == 265
    d = paper["trials"]
    assert [(v["cases"], v["success"]) for v in d.values()] == [
        (265, 259),
        (260, 188),
        (130, 130),
        (72, 72),
    ]
    for s, percentage, no_jet in (("rated", 72.53843586, 83), ("fixed", 63.64010740, 74)):
        r = paper[s]["all"]
        assert r["decision"] == {"combined": 130}
        assert r["zero"] == no_jet
        assert r["sum_saving_pct"] == pytest.approx(percentage)
        assert r["sum_saving_pct"] != pytest.approx(r["saving_pct"]["mean"])
        assert r["base_no_propellant"] == 0
        assert r["saving_pct"]["minimum"] > 0
        assert r["saving_pct"]["maximum"] == pytest.approx(100, abs=1e-12)
    assert paper["rated"]["all"]["work_increased"] == 94
    assert paper["rated"]["all"]["peak_increased"] == 110
    assert paper["fixed"]["all"]["aux_increased"] == 3
    assert paper["generous"]["all"]["sum_saving_pct"] is None


@pytest.mark.parametrize("vehicle", fuel.ORDER)
def test_no_zero_times_and_consistent_example(vehicle, trials):
    slot = vehicle, 8, "rated"
    group = trials[fuel.label(*slot)]
    a = fuel.checked(slot, group)
    shots = read(OUT / f"replay/fuel-{vehicle}.json")
    assert set(shots) == {"locked", "active"}
    for name, trial in fuel.selected(slot, group):
        clip = shots[name]
        assert clip["summary"]["command"] == digest(trial["commands"])
        assert clip["summary"]["time"] == 18
        sample = trial["readings"][-1]
        assert sample["samples"] == 48001
        assert clip["closure_deg"] < 0.00001
        assert len(clip["t"]) == 1001
        np.testing.assert_allclose(clip["t"], np.arange(1001) / 50, rtol=0, atol=1e-8)
        assert np.max(np.abs(clip["progress_deg"][0])) < 1e-9
        assert sum(clip["progress_deg"][-1]) == pytest.approx(30, abs=0.0011)
        np.testing.assert_allclose(clip["capacity_Nms"], a.fraction * a.scale)
        assert clip["impulse_Ns"][-1] == pytest.approx(sample["scalar_Ns"], abs=1e-4)
        assert clip["work_kJ"][-1] == pytest.approx(sample["work_kJ"], abs=1e-4)
        assert min(np.diff(clip["impulse_Ns"])) > -1e-4
        assert np.ptp(clip["impulse_Ns"][900:]) < 1e-5
        assert max(abs(np.asarray(clip["wheel_pct"][900:])).ravel()) < 0.01
    p, A = momentum(a.original.m, a.start[:-3])
    q, B = momentum(a.rig.m, a.start)
    np.testing.assert_allclose(q, p, atol=1e-10)
    np.testing.assert_allclose(B[:, :-3], A, atol=1e-7)
    np.testing.assert_allclose(B[:, -3:], a.inertia * np.eye(3), atol=1e-8)


@pytest.mark.parametrize("key", fuel.ORDER)
def test_wheel_only_cases_have_no_saving_denominator(key, trials):
    slot = key, 8, "generous"
    r = fuel.compare(slot, trials[fuel.label(*slot)])
    assert r["result"] == "wheel_only" and r["seconds"] == 18
    assert r["baseline_Ns"] == r["selected_Ns"] == 0
    assert r["saving_pct"] is r["motion_Ns"] is None
    assert r["base_work_kJ"] > 0


@pytest.mark.parametrize(
    "field",
    [
        "scalar_Ns",
        "kg_2000",
        "peak_thrust_N",
        "time_s",
        "step_s",
        "samples",
        "reserve",
        "error_deg",
        "return_deg",
        "rest_deg_s",
        "hold_rate_deg_s",
        "P_error_Ns",
        "wheel_use",
    ],
)
def test_unrelated_or_invalid_reading_fails(trials, field):
    slot = "zeong", 8, "rated"
    group = deepcopy(trials[fuel.label(*slot)])
    a = fuel.checked(slot, group)
    t = dict(fuel.selected(slot, group))["active"]
    t["readings"][1][field] = -1.0 if field == "reserve" else 1e12
    with pytest.raises(ValueError):
        fuel.check_program(a, False, t)


def test_do_not_fill_in_missing_trials(trials):
    slot = "ball", 8, "rated"
    rows = deepcopy(trials[fuel.label(*slot)])
    with pytest.raises(ValueError):
        fuel.checked(slot, rows[:1])
    for r in rows:
        if "active" in r:
            r["active"]["commands"] = r["active"]["readings"] = None
    recovered = fuel.compare(slot, rows)
    assert recovered["motion_Ns"] is None
    assert recovered["selected_Ns"] == recovered["baseline_Ns"] > 1
    assert recovered["result"] == "not_found"


def test_bounds_and_tolerance():
    r = floor.save(False)
    a = r["summary"]["rated"]
    assert [a["vehicles"][k]["below_floor"] for k in fuel.ORDER] == [24, 25, 26, 0, 21]
    assert a["all"]["below_capacity"] == 90
    assert a["all"]["below_floor"] == 96
    assert a["all"]["minimum_gap_Ns"] > 490
    assert a["all"]["separated_with_firing"] == 13
    assert r["summary"]["fixed"]["all"]["below_floor"] == 85
    assert r["summary"]["generous"]["all"]["zero_lower"] == 5
    for d in r["rows"]:
        assert d["locked_Ns"] >= d["floor_Ns"] >= d["capacity_Ns"] >= d["hub_only_Ns"] >= 0
        assert d["below_floor"] == (d["active_Ns"] + 0.01 < d["floor_Ns"])
        if d["projected"]:
            assert np.linalg.norm(d["witness"]) == pytest.approx(1.0)
        else:
            assert d["witness"] is None


def test_spherical_rigid_solution():
    # With symmetric inertia and no wheel momentum the geodesic bound
    # has a known two-impulse limit including the angular-speed tolerance.
    I = 100.0
    J = 0.1
    lever = 2.0
    t = Rotation.from_rotvec(DIRECTIONS[8] * np.pi / 6)
    d = floor.bound(t, I=I * np.eye(3), J=J, lever=lever, limit=np.zeros(3), effort=np.ones(3))
    expected = (2 * I * (np.pi / 6 - floor.EPS) / 18 - floor.EPS * (I + np.sqrt(3) * J)) / lever
    assert d["floor_Ns"] == pytest.approx(expected)
    assert d["rotor_allowance_rad"] == 0
    assert d["inverse_norm"] == pytest.approx(1 / I)


def test_box_corner_bound_holds_for_random_rotor_momenta():
    rng = np.random.default_rng(1063)
    for key in fuel.ORDER:
        a, _ = fuel.assembly(key, 8, "rated")
        h = floor.hardware(a)
        axes, P = floor.witnesses(h["I"])
        t = Rotation.from_rotvec(DIRECTIONS[8] * np.pi / 6)
        assert np.all(floor.travel(t, axes) <= t.magnitude())
        X = P @ np.linalg.inv(h["I"])
        max_norm = floor.corner_radius(X, h["limit"])
        for _ in range(24):
            sample = rng.uniform(-h["limit"], h["limit"])
            assert np.all(np.linalg.norm(X @ sample, axis=1) <= max_norm + 1e-9)
