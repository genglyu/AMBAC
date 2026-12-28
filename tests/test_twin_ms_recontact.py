"""Post-unlock contacts are integrated, including a check against each free body."""

# ruff: noqa: E402
import numpy as np
import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.ms_armed import OUT, Trial
from ambac.twin.ms_armed_contact import initialize, solve
from ambac.twin.ms_playback import armed_samples
from ambac.twin.ms_trials import read

DEST = OUT / "recontact"


def test_post_release_has_two_free_roots_and_preserves_inertia():
    packet = read(OUT / "timing/offset-080/event.json")
    both = []
    for shape in ("boss", "box"):
        c, r, m, d = initialize(Trial(offset_ms=-80), packet, shape)
        assert not d.ncon and m.nu == 21 and m.nq == 35 and m.nv == 33
        assert m.npair > r.m.npair and m.body_subtreemass[0] == pytest.approx(64500)
        assert c.left_shield_kg is None and c.right_hand == Trial().hand
        np.testing.assert_allclose(d.subtree_linvel[0], 0, atol=1e-8)
        both.append((d.qpos.copy(), d.qvel.copy(), d.energy.copy()))
    for a, b in zip(*both, strict=True):
        np.testing.assert_allclose(a, b, atol=1e-9)
    for bad in (Trial(mode="keep"), Trial(item="hilt"), Trial(shield_kg=1000)):
        with pytest.raises(ValueError):
            initialize(bad, packet, "box")


def test_coupled_contact_is_reproducible_and_impulse_transfers():
    r, z = solve(OUT / "timing/offset-080", "boss")
    assert r["passed"] and r["contact"]["count"] == 1
    assert {r["contact"]["episodes"][0][k] for k in ("geom1", "geom2")} == {"pad", "collision_fore_l_1"}
    assert 7.582 < r["first_contact_s"] < 7.584
    assert 1400 < r["contact_Ns"] < 1500 and r["contact_J"] < 0
    J = z["impulse"]
    np.testing.assert_allclose(61500 * (z["velocity"] - z["velocity"][0]), -J, atol=0.001)
    u = z["qvel"][:, -6:-3]
    np.testing.assert_allclose(3000 * (u - u[0]), J, atol=0.001)
    assert np.max(np.linalg.norm(J[z["t"] < 7.582], axis=1)) == 0


def test_impact_refinement_and_closed_loop_continuation():
    if not (DEST / "feedback/summary.json").exists():
        pytest.skip("No contact study")
    rows = read(DEST / "summary.json")
    assert len(rows) == 14 and all(r["passed"] for r in rows)
    for row in rows:
        assert (row["contact_Ns"] > 0) == (row["offset_ms"] == -80)
        assert row["balance_J"] < 0.01 and row["balance_Nms"] < 1e-3
    for shape in ("box", "boss"):
        hits = [r for r in rows if r["shape"] == shape and r["offset_ms"] == -80]
        assert {r["refinement"] for r in hits} == {1, 2, 4}
        assert np.ptp([r["contact_Ns"] for r in hits]) < 1
        assert np.ptp([r["final_deg"] for r in hits]) < 0.001
    result = read(DEST / "feedback/summary.json")
    assert len(result) == 4
    for r in result:
        assert r["coarse_pass"] and r["refined_pass"] and not r["hits"]
        assert r["target_error_deg"] < 0.0001 and r["error_m_s"] < 1e-6
        assert r["final_speed_m_s"] == pytest.approx(0.2 if r["action"] == "correct" else 0, abs=1e-6)


def test_early_replay():
    if not (DEST / "feedback/boss_stop/flight.npz").exists():
        pytest.skip("No archived contact recovery")
    z = armed_samples("rifle", "early")
    assert np.min(np.diff(z["t"])) > 0.00099
    assert {7.518, 7.52, 7.582, 7.583, 7.631, 12.16} <= set(z["t"])
    assert z["t"][z["free"].index(True)] == 7.52
    assert z["contact"][z["t"].index(7.582)] == 0
    assert 0 < z["contact"][z["t"].index(7.583)] < z["contact"][-1]
    assert z["angle"][-1] < 0.001 and z["speed"][-1] < 0.00001
