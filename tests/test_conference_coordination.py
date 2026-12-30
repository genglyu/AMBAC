"""Check variation lengths and ordered bounds without timing new searches."""

import numpy as np
import pytest

pytest.importorskip("casadi")

from scripts.conference import coordination as coord
from scripts.conference.media import read


def test_single_monotone_span_has_equal_polygon_and_chord_lengths():
    # Two axes moving together, their individual speed bounds are 1 s and 3 s.
    x = np.array([[2.0, -6.0]])
    for k in (1, 4, 128):
        y = coord.enclosure(x, [2.0, 2.0], k)
        np.testing.assert_allclose(y["sum_s"], [4.0, 4.0], rtol=1e-12)
        np.testing.assert_allclose(y["parallel_s"], [3.0, 3.0], rtol=1e-12)


def test_permutation_and_joint_unit_invariance():
    rng = np.random.default_rng(333)
    q = rng.normal(size=(10, 6))
    v = np.arange(1, 7)
    scale = np.array([10, 0.4, 0.12, 1.3, 0.7, 180 / np.pi])
    for k in (2, 13, 48):
        a = coord.enclosure(q, v, k)
        b = coord.enclosure((q * scale)[:, ::-1], (v * scale)[::-1], k)
        for x in ("sum_s", "parallel_s"):
            assert a[x][0] < a[x][1]
            np.testing.assert_allclose(a[x], b[x], rtol=2e-12)


@pytest.mark.parametrize("v", [[0.0], [-5.0], [np.inf], [np.nan], [1, 1]])
def test_no_unbounded_or_mismatched_drives(v):
    with pytest.raises(ValueError):
        coord.enclosure([[3.0]], v)


def test_all_22_path_replans_and_their_recorded_speeds():
    recorded = read(coord.PATH)
    computed = coord.calculate()
    assert computed["version"] == recorded["version"]
    assert len(recorded["results"]) == 22
    for stored, actual in zip(recorded["results"], computed["results"], strict=True):
        assert stored["key"] == actual["key"]
        old = actual["original"]
        new = actual["replanned"]
        for kind in ("original", "replanned"):
            for field in ("parallel_s", "sum_s"):
                lo, hi = actual[kind][field]
                assert hi - lo < 0.00006
                np.testing.assert_allclose(stored[kind][field], [lo, hi], rtol=1e-10)
        assert new["duration_s"] < old["duration_s"]
        assert new["parallel_s"][1] < old["parallel_s"][0]
        assert old["sum_s"][1] < new["sum_s"][0]
