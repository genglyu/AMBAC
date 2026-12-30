"""Data integrity for observed simultaneous actuation and the optional actuator set."""

import csv
from copy import deepcopy

import numpy as np
import pytest

pytest.importorskip("casadi")

from ambac.twin.control.coupled.command import Program
from ambac.twin.control.coupled.seed import Seed
from ambac.twin.design_data import ORDER
from scripts.conference import direct_records as dr
from scripts.conference import pathcheck, renewed, selection, showcase, valve_test
from scripts.conference.media import OUT, read


@pytest.fixture(scope="module")
def trials():
    return {dr.code(r): r for r in renewed.load()}


@pytest.fixture(scope="module")
def catalogue():
    data = read(selection.PATH)
    assert data == selection.collect()
    return data


def test_preserve_failures_and_all_interventions(trials):
    assert len(trials) == 480
    assert sum(r["passed"] for r in trials.values()) == 368
    for group, count in (("revised", 390), ("unlock", 78)):
        assert sum(c[0] == group for c in trials) == count
    for m, n in (("limbs", 74), ("jets", 130), ("both", 76)):
        assert sum(r["passed"] for (a, _, _, b), r in trials.items() if a == "revised" and b == m) == n
    assert sum(r["passed"] for (g, *_), r in trials.items() if g == "unlock") == 76
    for name, r in trials.items():
        if not r["passed"]:
            assert "readings" not in r and r["attempts"][-1]["reason"]
        else:
            assert r["readings"][1]["time_s"] > 0
        if name[0] == "unlock":
            assert r["seed"] == dr.identifier(("primary", name[1], name[2], "jets"))


def test_reference_clock_and_seed_do_not_cross_physical_tasks(trials):
    r = trials["revised", "rx78", 8, "limbs"]
    p = Program.read(r["commands"])
    with pytest.raises(ValueError, match="Different target"):
        Seed.prepare("rx78", 8, dr.case("rx78", 9), "limbs", p)
    z = Seed.prepare("rx78", 8, dr.case("rx78", 8), "limbs", p)
    n = len(p.ticks)
    assert np.isclose(sum(z.fractions()), 1)
    assert z.guess("rx78", 8, n, None) == p.seconds
    assert z.guess("rx78", 8, n, 690) > p.seconds
    for k, i, m in (("zaku", 8, n), ("rx78", 9, n), ("rx78", 8, n + 1)):
        with pytest.raises(ValueError, match="transfer"):
            z.guess(k, i, m, None)


def test_passive_scaling_and_active_power_verification(trials):
    for key in ORDER[:2]:
        for scale in ("rated", "half"):
            row = trials["stretch-" + scale, key, 8, "limbs"]
            t = row["readings"][1]["time_s"]
            assert row["passive_ticks"] / 25 == t
            for m in ("limbs", "both"):
                z = trials["warm-" + scale, key, 8, m]
                assert z["settings"]["power_kw"] == row["settings"]["power_kw"]
                for y in z["readings"]:
                    assert y["peak_power_kW"] <= row["settings"]["power_kw"]
                    assert y["time_s"] < t
            new = deepcopy(row)
            new["passive_ticks"] += 1
            with pytest.raises(ValueError):
                renewed.check(dr.code(new), new)
    r = trials["stretch-half", "zaku", 8, "limbs"]
    z = renewed.check(dr.code(r), r, replay=True)
    assert not z["u"].any()
    assert np.isclose(z["t"][-1], 3.16)


def test_only_the_original_command_is_used_in_a_shutoff(trials):
    src = trials["warm-rated", "rx78", 8, "both"]
    rec = next(
        t
        for t in read(valve_test.PATH)["trials"]
        if t["group"] == src["study"] and t["vehicle"] == "rx78"
    )
    valve_test.check(src, rec)
    off = valve_test.counterpart(src, rec, repair=False)
    assert not np.any(off["commands"]["valves_N"])
    assert off["commands"]["accel_rad_s2"] == src["commands"]["accel_rad_s2"]
    assert 0.00098 < off["readings"][1]["error_deg"] < 0.001
    with pytest.raises(ValueError, match="Unpaired"):
        valve_test.check(src, dict(rec, axis=0))
    with pytest.raises(ValueError):
        valve_test.check(src, dict(rec, off_failed="contradictory"))


def test_isolated_repair_is_not_counted_as_actual_firing():
    rows = valve_test.load(dr.load() + renewed.load())
    assert len(rows) == 83
    assert sum("off_verified" in r for r in rows) == 61
    assert sum("repair" in r for r in rows) == 65
    ball = next(r for r in rows if r["vehicle"] == "ball" and r["group"] == "revised")
    assert "off_verified" not in ball and all("failure" in t for t in ball["off"])
    assert ball["ideal_tracking"]["torque_frac"] > 1.07
    assert all("off_verified" in r for r in rows if r["group"].startswith("warm-"))


def test_com_path_not_just_endpoint():
    base = pathcheck.load()
    assert len(base) == 130 and max(m["max_com_m"] for r in base for m in r["readings"]) < 1e-8
    new = deepcopy(base[0])
    new["readings"][0]["max_com_m"] = 0.0002
    with pytest.raises(ValueError):
        pathcheck.check(new["code"], new)


def test_optional_set_keeps_zero_fuel_route_and_fallback(catalogue):
    p = selection.table(catalogue)
    assert p.shape == (5, 26, 4)
    assert np.all(p[:, :, 3] == np.min(p[:, :, :3], axis=2))
    assert np.min(p) == 11
    assert np.isfinite(p).sum((0, 1)).tolist() == [130, 130, 129, 130]
    np.testing.assert_array_equal(p[:, 8, 3], [12, 13, 57, 76, 69])
    assert np.sum(p <= 100, axis=(0, 1)).tolist() == [77, 82, 128, 129]
    assert np.sum(p <= 450, axis=(0, 1)).tolist() == [116, 130, 129, 130]
    lead = np.min(p[:, :, :2], axis=2) - p[:, :, 3]
    assert (lead > 0).sum(axis=1).tolist() == [6, 1, 24, 25, 10]
    assert (lead > 1).sum() == 57
    assert np.all(lead[:2] <= 1)
    for k in ORDER[:2]:
        v = catalogue["vehicles"][k][8]["choices"]
        assert v["limbs"] == v["allow"] and v["both"]["ticks"] == v["allow"]["ticks"]
        assert v["both"]["kg"] > 0
    assert catalogue["vehicles"]["oggo"][9]["choices"]["allow"]["mode"] == "jets"


@pytest.mark.parametrize(
    ("field", "wrong"),
    [
        ("ticks", 0),
        ("ticks", True),
        ("ticks", 33.0),
        ("kg", np.inf),
        ("impulse_Ns", -1),
        ("spin_deg_s", np.nan),
        ("error_deg", -0.01),
        ("work_kJ", np.nan),
        ("margin", 0),
        ("peak_kW", -1),
        ("load", 1.01),
        ("mode", "allow"),
    ],
)
def test_reject_silent_corruption_even_in_slower_candidates(catalogue, field, wrong):
    t = catalogue["vehicles"]["ball"][8]["choices"]
    with pytest.raises(ValueError):
        selection.choose([t["limbs"], t["both"], dict(t["jets"], **{field: wrong})])


def test_disallow_stronger_permission_losing_a_witness(catalogue):
    t = deepcopy(catalogue)
    c = t["vehicles"]["ball"][8]["choices"]
    c["allow"] = c["jets"]
    with pytest.raises(ValueError):
        selection.table(t)


def test_movie_and_spreadsheet_are_same_controllers_as_paper(catalogue, tmp_path):
    assert showcase.study(render=False) == read(showcase.PATH)
    path = tmp_path / "selection.csv"
    selection.write_csv(catalogue, path)
    assert path.read_bytes() == (OUT / "selection.csv").read_bytes()
    with path.open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 520
    assert all(
        int(r["ticks"]) == round(25 * float(r["duration_s"])) > 0 for r in rows if int(r["verified"])
    )
    blanks = [r for r in rows if r["verified"] == "0"]
    assert len(blanks) == 1 and blanks[0]["permission"] == "both" and blanks[0]["vehicle"] == "oggo"
    assert not (blanks[0]["ticks"] or blanks[0]["duration_s"])
