"""Cross-check computed moments, valid clocks and paired actuator studies."""

from copy import deepcopy

import numpy as np
import pytest

pytest.importorskip("casadi")

from ambac.twin.control.coupled.command import Program
from ambac.twin.control.coupled.correct import factors
from ambac.twin.control.coupled.dynamics import body
from ambac.twin.control.coupled.search import partition
from ambac.twin.control.coupled.transcribe import collocation
from ambac.twin.design_data import ORDER
from scripts.conference import direct_records as dr
from scripts.conference import nozzle_bound as nb


@pytest.mark.parametrize("key", ORDER)
def test_moving_com_recursion_matches_mujoco_generalized_forces(key):
    _, ch, c = dr.template(key)
    r = c.rig
    ids = np.flatnonzero(r.usable)
    dyn = body(r, ids)
    rng = np.random.default_rng(101)
    for _ in range(4):
        q, v, a = rng.normal(size=(3, len(ch.x.q)))
        w = rng.normal(size=3)
        u = r.caps * rng.random(r.ng)
        dw, acc, tau = [np.array(k).ravel() for k in dyn(q, v, a, w, u[ids])]
        x = r.at(q, v, a, w, dw, acc)
        np.testing.assert_allclose(x.w, x.B @ u, atol=3.0e-7, rtol=0)
        np.testing.assert_allclose(x.tau - x.D @ u, tau, atol=3.0e-8, rtol=0)


def test_gauss_stage_integrals_and_exact_cubic_clock():
    for n in (3, 4):
        z, b = collocation(n)
        for k in range(n):
            np.testing.assert_allclose(z**k @ b, np.r_[z, 1.0] ** (k + 1) / (k + 1), atol=1e-12)
    steps = partition(0.459, 10)
    assert steps.sum() == 12 and steps.min() >= 1
    dt = steps * 0.04
    t = np.r_[0.0, np.cumsum(dt)]
    x, v, _ = factors(dt)
    np.testing.assert_allclose(x @ (6 * t), t**3)
    np.testing.assert_allclose(v @ (6 * t), 3 * t**2)
    for bad in (0, -1, np.inf, np.nan):
        with pytest.raises(ValueError):
            partition(bad, 10)


@pytest.fixture(scope="module")
def trials():
    return {dr.code(r): r for r in dr.load()}


def test_no_missing_attempts_or_false_zero_times(trials):
    assert len(trials) == 410 and set(trials) == set(dr.registered())
    assert sum(i[0] == "primary" for i in trials) == 390
    for slot, r in trials.items():
        dr.check(r, slot)
        if r["passed"]:
            assert r["readings"][1]["time_s"] >= 0.04
        else:
            assert "readings" not in r and "commands" not in r
    times = {
        (k, m): r["readings"][-1]["time_s"]
        for (s, k, i, m), r in trials.items()
        if s == "primary" and i == 8 and r["passed"]
    }
    assert [times[k, "both"] for k in ORDER] == [0.48, 0.52, 2.48, 3.04, 2.76]
    assert [times[k, "jets"] for k in ORDER] == [3.48, 6.72, 4.36, 3.36, 2.80]
    assert [times[k, "limbs"] for k in ORDER[:3]] == [0.48, 0.52, 4.64]


@pytest.mark.parametrize(
    "field,wrong",
    [
        ("time_s", 0.0),
        ("samples", 0),
        ("step_s", 1 / 600),
        ("reserve", 0.0),
        ("hold_rate_deg_s", 0.0011),
        ("path_error_m", 0.00011),
        ("joint_drift_deg", 0.0012),
        ("kg_2000", 0.0),
        ("scalar_Ns", float("nan")),
    ],
)
def test_modified_record_fails_on_either_step(trials, field, wrong):
    slot = ("primary", "ball", 8, "both")
    for i in (0, 1):
        row = deepcopy(trials[slot])
        row["readings"][i][field] = wrong
        with pytest.raises(ValueError):
            dr.check(row, slot)


def test_commands_are_not_interchangeable(trials):
    slot = "primary", "ball", 8, "both"
    rig = dr.template("ball")[2].rig
    for mode in ("limbs", "jets"):
        with pytest.raises(ValueError, match="actuation"):
            Program.read(trials[slot]["commands"]).validate(rig, mode)
        restricted = Program.read(trials["primary", "ball", 8, mode]["commands"])
        restricted.validate(rig, "both")
    for invalid in (0, 0.5, 1.0, -1, 100000):
        record = deepcopy(trials[slot])
        record["commands"]["ticks"][2] = invalid
        with pytest.raises(ValueError):
            dr.check(record, slot)
    record = deepcopy(trials[slot])
    record["commands"]["accel_rad_s2"][0][2] += 0.2
    with pytest.raises(ValueError):
        dr.check(record, slot)
    record = deepcopy(trials[slot])
    record["settings"]["relaxed"] = True
    with pytest.raises(ValueError):
        dr.check(record, slot)


def test_replay_both_actuator_families_and_their_coast(trials):
    row = trials["wide", "ball", 8, "both"]
    z = dr.program_checks(row, replay=True)
    active = z["t"] < row["readings"][1]["time_s"] - 1.0e-8
    assert z["u"][active].any() and z["tau"][active].any()
    assert not z["u"][~active].any() and not z["tau"][~active].any()


def test_momentum_argument_and_support_bound(trials):
    for key, ref in zip(ORDER, nb.read(nb.OUTPUT)["results"], strict=True):
        cur = nb.evaluate(key, 2)
        relaxed = cur["arbitrary"]["lower_s"]
        static = cur["balanced"]["lower_s"]
        assert 0 < relaxed <= static
        assert np.isclose(static, ref["balanced"]["lower_s"])
        assert np.isclose(relaxed, ref["arbitrary"]["lower_s"])
        assert all(
            trials["primary", key, i, "jets"]["readings"][-1]["time_s"] > static for i in range(26)
        )
        if key in ("rx78", "zaku"):
            assert trials["primary", key, 8, "limbs"]["readings"][-1]["time_s"] < relaxed
    # A sphere spinning about a single torque axis realizes the ideal triangular speed profile.
    assert np.isclose(nb.necessary(0.5, [3, 3, 3], 6, 0), 1.0)
