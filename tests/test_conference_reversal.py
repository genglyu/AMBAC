"""Signed log-coordinate integrals and genuine replay of reversed command streams."""

from copy import deepcopy

import numpy as np
import pytest

pytest.importorskip("casadi")

from ambac.twin.control.coupled.command import Program
from ambac.twin.control.gate import digest
from scripts.conference import fuel, fuel_audit, opposite, symmetry
from scripts.conference.media import read


@pytest.fixture(scope="module")
def proposals():
    return opposite.menu(fuel.documents())


@pytest.fixture(scope="module")
def arm():
    return ("zaku", 3, "rated", "active")


def test_reconstruction_has_no_missing_signs_or_rotor_states():
    data = fuel_audit.summary()
    assert data["replays"] == 525
    assert data["resolutions"] == [1200, 2400]
    assert data["maximum_error_deg"] < 2e-6
    assert data["maximum_drift_deg_s"] < 2e-9
    entries = {(r["trial"], r["arm"]): r for r in data["results"]}
    assert len(entries) == 525
    active = np.array(
        [r["components_deg"] for (k, a), r in entries.items() if a == "active" and k.startswith("rated")]
    )
    assert active.shape == (130, 3)
    assert np.max(abs(active.sum(axis=1) - 30)) < 0.0011
    assert ((active < -1e-4).sum(axis=0) == [2, 0, 1]).all()
    assert entries["rated-zaku-03", "active"]["components_deg"][-1] == pytest.approx(-4.001088, abs=1e-5)


def test_double_reversal_and_ineligible_clock(proposals, arm):
    for k, b in proposals.items():
        assert opposite.opposite(opposite.opposite(k)) == k
        p = Program.read(b["commands"])
        q = opposite.invert(p)
        assert opposite.invert(q).export() == b["commands"]
        # No sign switch or implicit jet reversal. Velocity, not acceleration, changes sign.
        assert np.array_equal(q.ddq[:, ::-1], p.ddq)
        assert np.array_equal(q.levels[:, ::-1], p.levels)
        assert 0.04 * (q.levels @ q.ticks).sum() == pytest.approx(opposite.impulse(b), abs=1e-5)
    bad = Program.read(proposals[arm]["commands"])
    bad.ticks[0] += 1
    with pytest.raises(ValueError, match="clock"):
        opposite.invert(bad)


def test_registered_reversal_includes_each_improvable_baseline(proposals):
    r = symmetry.build()
    assert r["attempts"] == len(opposite.offers(proposals)) == 73
    assert not r["discarded"]
    assert len(proposals) == 520
    for k, nm, na, below, zero, percent in (
        ("fixed", 6, 22, 88, 74, 64.524),
        ("rated", 24, 21, 98, 86, 74.92995),
    ):
        total = r["summary"][k]["total"]
        assert total["n"] == total["less"] == 130
        assert total["changed_locked"] == nm and total["changed_active"] == na
        assert total["below"] == below and total["no_thrust"] == zero
        assert total["saving_pct"] == pytest.approx(percent, abs=1e-4)
        assert max(total["residuals_Ns"][1::2]) < 0.01


def test_counterexample_charges_power_and_validates_current_task(proposals, arm):
    t = read(symmetry.RESULT)["packets"][opposite.tag(arm)]
    result, changed = symmetry.validated(arm, proposals, {arm: t})
    assert changed and result["scalar_Ns"] == 0 and result["time_s"] == 18
    source = opposite.opposite(arm)
    assert opposite.impulse(proposals[arm]) > 40_000
    assert source == ("zaku", 22, "rated", "active")
    assert result["peak_power_kW"] == pytest.approx(113.55, abs=0.01)
    assert result["peak_power_kW"] < proposals[source]["readings"][-1]["peak_power_kW"]
    assert t["program"] != digest(proposals[source]["commands"])
    assert np.array(t["components_deg"]) == pytest.approx([29.304423, 0.695577, 0], abs=1e-6)


@pytest.mark.parametrize(
    "field", ["parent", "reserve", "rest", "clock", "records", "program", "discard", "rotor"]
)
def test_mutated_reverse_record_is_not_accepted(proposals, arm, field):
    doc = deepcopy(read(symmetry.RESULT)["packets"][opposite.tag(arm)])
    if field == "parent":
        doc["parent"] = list(arm)
    if field == "clock":
        doc["readings"][0]["time_s"] = 0
    if field == "reserve":
        doc["readings"][-1]["reserve"] = 0
    if field == "rest":
        doc["readings"][0]["hold_rate_deg_s"] = 0.01
    if field == "records":
        doc["readings"].pop()
    if field == "program":
        doc["program"] = digest(proposals[arm]["commands"])
    if field == "discard":
        doc["discard"] = "limit"
    if field == "rotor":
        doc["components_deg"][1] *= -1
    with pytest.raises(ValueError):
        symmetry.validated(arm, proposals, {arm: doc})


def test_genuine_rejection_keeps_the_direct_candidate(proposals, arm):
    src = read(symmetry.RESULT)["packets"][opposite.tag(arm)]
    doc = {k: v for k, v in src.items() if k not in ("readings", "trace", "components_deg", "error_deg")}
    result, changed = symmetry.validated(arm, proposals, {arm: doc | dict(discard="candidate rejected")})
    assert not changed and result == proposals[arm]["readings"][-1]
