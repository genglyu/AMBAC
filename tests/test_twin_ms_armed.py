"""Loaded bilateral AMBAC, release without a kick and its counterfactuals."""

# ruff: noqa: E402
from pathlib import Path

import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.ms_armed import ITEMS, MODES, OUT, START, Trial, controller, local_shield, rig
from ambac.twin.ms_trials import read
from ambac.twin.payload import simulate


@pytest.mark.parametrize(
    "change",
    [
        dict(item="chain"),
        dict(mode="eject"),
        dict(mode="open", offset_ms=4),
        dict(offset_ms=True),
        dict(offset_ms=1),
        dict(offset_ms=500),
        dict(hand_kg=True),
        dict(extended=1),
        dict(speed_m_s=0),
        dict(shield_kg=np.inf),
    ],
)
def test_reject_bad_armed_input(change):
    with pytest.raises(ValueError):
        Trial(**change)


def test_solver_on_new_rig_without_stored_trajectories(tmp_path):
    trial = Trial()
    pair, plants = rig(trial, tmp_path)
    args = controller(plants, pair[0].q, trial)
    assert pair[0].q.shape == pair[1].q.shape == (21,)
    assert pair[0].right_hand == pair[1].right_hand == trial.hand
    for stage in ("loaded", "retained"):
        for ext in ("xml", "urdf"):
            assert (tmp_path / f"{stage}.{ext}").is_file()
    samples = args["trajectory"](np.array([0.0, 3.2, 3.84, START, 7.6, 8.16]))
    np.testing.assert_allclose(samples.dq[[0, 1, 2, 3, 5]], 0, atol=1e-10)
    np.testing.assert_allclose(samples.q[[0, 3, 4, 5]], [args["q"]] * 4, atol=1e-10)
    np.testing.assert_allclose(samples.dq[4], args["rates"], atol=1e-10)
    for patch in (dict(mode="keep", release_offset_s=0.002), dict(release_offset_s=0.003)):
        with pytest.raises(ValueError):
            simulate(plants, dt=0.002, **(args | patch))


@pytest.mark.parametrize("item", ITEMS)
def test_action_summary(item):
    if not (OUT / "summary.json").exists():
        pytest.skip("Run python -m ambac.twin.ms_armed to generate the action table")
    results = [r for r in read(OUT / "summary.json") if r["item"] == item]
    rows = {r["mode"]: r for r in results if r["extended"]}
    (standard,) = (r for r in results if not r["extended"])
    assert standard["mode"] == "throw" and standard["both_pass"]
    assert standard["carrier_speed_m_s"] == pytest.approx(0.2, abs=1e-6)
    assert 0.63 < standard["mesh_cover"] < 0.65
    assert 0.87 < rows["throw"]["mesh_cover"] < 0.89
    assert standard["guard_work_kJ"] < rows["throw"]["guard_work_kJ"]
    assert set(rows) == set(MODES)
    for mode, speed in dict(throw=0.2, gentle=0.1, keep=0.0, open=0.0).items():
        r = rows[mode]
        assert r["both_pass"] and r["fuel_kg"] == 0
        assert r["carrier_speed_m_s"] == pytest.approx(speed, abs=1e-6)
        assert r["min_shield_gap_m"] > 0 and r["final_angle_deg"] < 0.01
        if mode != "keep":
            assert r["shield_speed_m_s"] == pytest.approx(speed * 61.5 / 3, abs=1e-5)
    assert rows["throw"]["stroke_work_kJ"] > 3 * rows["gentle"]["stroke_work_kJ"]
    assert rows["open"]["final_latch_gap_m"] < 1e-5


@pytest.mark.parametrize("item", ITEMS)
def test_shield_trajectory_and_retention_control(item):
    folder = Path(OUT, item)
    if not (folder / "throw" / "flight.npz").exists():
        pytest.skip("Trajectory archive required")
    r = read(folder / "throw" / "result.json")
    j = r["release_index"]
    with np.load(folder / "throw" / "flight.npz") as z, np.load(folder / "keep" / "flight.npz") as k:
        assert z["latched"][:j].all() and not z["latched"][j:].any() and k["latched"].all()
        assert z["shoulder_clear"][j].all() and z["shoulder_clear"][np.argmin(abs(z["t"] - 3.2))].all()
        for label in ("qpos", "qvel", "shield", "twist"):
            np.testing.assert_allclose(z[label][: j + 1], k[label][: j + 1], atol=1e-7)
        np.testing.assert_allclose(z["qpos"][:, 7:], k["qpos"][:, 7:], atol=1e-7)
        np.testing.assert_allclose(z["com"], 0.0, atol=1e-6)
        np.testing.assert_allclose(z["momentum"][:, :6], 0.0, atol=0.02)
        np.testing.assert_allclose(
            z["shield"][j:, 1], z["shield"][j, 1] + 4.1 * (z["t"][j:] - 7.6), atol=1e-5
        )
        np.testing.assert_allclose(k["core_velocity"][-1], 0.0, atol=1e-6)
        np.testing.assert_allclose(z["core_velocity"][-1], [0.0, -0.2, 0.0], atol=1e-6)
        assert min(z[k].min() for k in ("adapter_gap", "weapon_gap", "shield_gap")) > 0.0
        p, R = local_shield(z)
        assert np.linalg.norm(p[-1] - p[j]) > 19.0
        np.testing.assert_allclose(np.linalg.det(R), 1.0, atol=1e-10)
    assert "left_shield_kg" in read(folder / "keep" / "final_state.json")
    for mode in MODES:
        end = read(folder / mode / "final_state.json")
        assert end["right_hand"]["item"] == item
        assert ("left_shield_kg" in end) == (mode == "keep")
        assert (folder / mode / "event.json").exists() == (mode != "keep")


def test_unlock_sensitivity_and_load_recalculation():
    table = OUT / "timing/summary.json"
    if not table.is_file():
        pytest.skip("Reproduce the unlock timing study first")
    rows = read(table)
    assert len(rows) == 17 and all(r["pass_agreement"] for r in rows)
    assert {r["hand_kg"] for r in rows if r["both_pass"]} == {1200, 1500, 1800}
    assert {r["offset_ms"] for r in rows if not r["all_clear"]} == {-80}
    for r in rows:
        assert r["both_pass"] == (r["offset_ms"] == 0)
        assert (r["first_contact_s"] is None) == r["all_clear"]
        if abs(r["offset_ms"]) == 2:
            assert 0.11 < r["max_final_deg"] < 0.12
            assert r["max_velocity_error_m_s"] < 0.001


def test_carrier_and_plate_during_braking():
    if not (OUT / "stop/summary.json").is_file():
        pytest.skip("Run the post-release feedback trials")
    accepted = read(OUT / "stop/summary.json")
    blocked = read(OUT / "unprotected/summary.json")
    assert len(accepted) == 10 and len(blocked) == 11
    for row in accepted:
        assert row["coarse_pass"] and row["refined_pass"] and not row["hits"]
        assert row["min_shield_gap_m"] > 5
        assert row["error_m_s"] < 1e-5 and row["target_error_deg"] < 1e-4
        assert row["final_speed_m_s"] == pytest.approx(0 if row["action"] == "stop" else 0.2, abs=1e-5)
        assert 0 < row["fuel_kg"] < 6.4
    for row in blocked:
        # The launcher changes the post-release attitude enough for one
        # unmasked solution to miss the moving shield on both grids.
        clear = row["item"] == "launcher" and row["mode"] == "throw"
        assert row["coarse_pass"] == row["refined_pass"] == clear
        if clear:
            assert not row["hits"]
        else:
            assert "measured/shoulder_fore_l/shield" in row["hits"]
    path = OUT / "stop/rifle_throw/flight.npz"
    if path.exists():
        with np.load(OUT / "rifle/throw/flight.npz") as a, np.load(path) as b:
            for key in ("shield", "twist", "qpos", "qvel"):
                np.testing.assert_allclose(a[key][-1], b[key][0], atol=1e-8, rtol=1e-9)
            np.testing.assert_allclose(b["twist"][:, 1], 4.1, atol=1e-6)
            assert np.linalg.norm(b["velocity"][-1]) < 1e-5
