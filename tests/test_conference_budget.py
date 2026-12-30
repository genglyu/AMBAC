"""Do not pool the extra axis-08 search with the primary budget trials."""

import pytest

pytest.importorskip("casadi")

from scripts.conference import budget_report as budget


def test_budget_has_130_primary_and_only_five_extended_cases():
    record = budget.process()
    assert record["runs"] == 135
    totals = record["all"]
    assert totals["n"] == 130 and totals["decision"] == {"gain": 115, "open": 4, "locked": 11}
    assert totals["improved"] == 119 and totals["zero"] == 36 and totals["below_bound"] == 50
    assert totals["work_increased"] == totals["peak_increased"] == 0
    assert totals["sum_saving_pct"] == pytest.approx(45.303949)
    assert set(record["example"]) == set(budget.ORDER)
    assert record["example"]["zeong"]["saving_pct"] == pytest.approx(1.74, abs=0.01)
    assert all(r["seconds"] == 18 and r["axis"] == 8 for r in record["example"].values())


@pytest.mark.parametrize("field", ["peak_power_kW", "work_kJ"])
def test_breaking_either_cap_in_either_grid_is_disqualifying(field):
    trial = dict(scalar_Ns=100, peak_power_kW=2, work_kJ=3)
    locked = {"readings": [trial, trial]}
    for pos in range(2):
        proposed = [trial | dict(scalar_Ns=20) for _ in range(2)]
        proposed[pos][field] += 0.01
        winner, valid = budget.choice({"locked": locked, "gain": {"readings": proposed}})
        assert winner == "locked" and not valid["gain"]
