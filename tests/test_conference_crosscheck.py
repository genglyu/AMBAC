"""Independent checks of the momentum reduction and noncommuting endpoint update."""

from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_trim import FLIGHT
from scripts.conference import crosscheck as cc
from scripts.conference.media import OUT, read

FOLDER = OUT / "data"


@pytest.mark.parametrize("key", ORDER)
def test_per_body_angular_momentum_and_registered_mass(key):
    g = cc.geometry(key)
    spin, orbital = map(np.array, [g["spin"], g["orbital"]])
    _, rig, _, inv = initial(key + FLIGHT[key][0])
    assert len(g["joints"]) == rig.m.nu
    np.testing.assert_allclose(spin + orbital, inv.conn.matrices(inv.q0), rtol=1e-12, atol=1e-8)
    np.testing.assert_allclose(
        (spin + orbital) @ np.vstack([g["reaction"], np.eye(rig.m.nu)]), 0, atol=1e-8
    )
    assert min(g["effective_eigenvalues"]) > 0
    archive = read(FOLDER / "crosscheck.json")["geometry"][key]
    for field in g:
        if field == "joints":
            assert archive[field] == g[field]
        else:
            np.testing.assert_allclose(archive[field], g[field], rtol=1e-11, atol=1e-8)


def test_collinear_increments_commute_but_their_order_matters_in_three_dimensions():
    w = np.linspace(0, 1, 11)[:, None] * np.array([[1, 2, -3]])
    expected = Rotation.from_rotvec([0.5, 1, -1.5])
    for method in ("magnus", "sum", "simpson"):
        assert cc.distance(cc.compose(w, method), expected) < 1e-10
    w[:, 1] **= 2
    assert cc.distance(cc.compose(w, "magnus"), cc.compose(w, "sum")) > 1
    assert cc.distance(cc.compose(w, "magnus"), cc.compose(-w[::-1], "magnus").inv()) < 1e-10


def test_crosscheck_large_residual_and_coarse_quaternion_solve():
    key = "ball"
    x = read(FOLDER / "shapes.json")["trajectories"][key + "-08"]["offsets_rad"]
    row = cc.one(key, np.array(x), False, cc.SEED + 4)
    assert row["reference_vs_target_deg"] < 1e-6
    assert row["gradient"]["norm_rad"] > 0.1
    assert max(row["gradient"]["max_abs"]) < 1e-6
    with pytest.raises(ValueError, match="policy"):
        cc.one(key, np.array(x), True, cc.SEED + 4)


def test_ten_geometries_all_integrators_same_samples_and_two_perturbations():
    table = read(FOLDER / "crosscheck.json")
    assert table["script"] == file_digest(Path(cc.__file__))
    for k, digest in table["source"].items():
        assert digest == file_digest(FOLDER / (k + ".json"))
    assert tuple(table["tolerances"]) == cc.TOLERANCES
    rows = table["records"]
    assert [(v["vehicle"], v["closed"]) for v in rows] == [(k, t) for k in ORDER for t in (False, True)]
    assert len(rows) * table["samples_per_path"] == 170
    for i, v in enumerate(rows):
        assert v["gradient"]["paths"] == 16 and v["gradient"]["seed"] == cc.SEED + i
        assert len(v["gradient"]["max_abs"]) == 2 and max(v["gradient"]["max_abs"]) < 1.95e-7
        assert v["relative_component_error"] < 3.14e-16
        assert v["reference_vs_target_deg"] < 2.49e-7
        assert v["reference_vs_coarser_deg"] < 6.04e-9
        assert tuple(q["subdivisions"] for q in v["convergence_deg"]) == cc.SUBDIVISIONS
    for method, expected in [("sum", 4.243), ("simpson", 3.244e-4), ("magnus", 2.459e-7)]:
        actual = max(v["convergence_deg"][cc.SUBDIVISIONS.index(100)][method] for v in rows)
        assert actual == pytest.approx(expected, rel=0.0004)
