"""Interior checks belong to candidate revisions, not to measured outcomes."""

from dataclasses import replace

import numpy as np
import pytest

from ambac.twin.control.adaptive.path import PathBook
from ambac.twin.control.adaptive.preview import interior_gap
from ambac.twin.controller import adapt
from scripts.conference import sampling
from scripts.conference.optical import STROKES


def test_interval_switch_is_explicit_and_binds_the_candidate(shape_files):
    with pytest.raises(ValueError):
        PathBook.read(shape_files[0], interleave=True)
    book = PathBook.read(shape_files[0], anticipate=True, interleave=True)
    assert book.record()["interleave"] and "interleave" not in replace(book, interleave=False).record()


def test_interior_paths_use_both_derivatives_and_seconds(monkeypatch):
    from types import SimpleNamespace

    from ambac.twin.control.adaptive import preview

    seen = []

    def inspect(model, d):
        seen.append(d.qpos[7:].copy())
        d.contact.dist[0] = 1.0e-3 + abs(d.qpos[7] - 0.05)

    monkeypatch.setattr(preview.mj, "mj_fwdPosition", inspect)
    q = np.zeros((3, 2))
    v = np.array([[5.0, 1.0], [-5.0, -1.0], [0.0, 0.0]])
    d = SimpleNamespace(qpos=np.zeros(9), ncon=1, contact=SimpleNamespace(dist=np.zeros(1)))
    guard = SimpleNamespace(data=d, model=None)
    gap, at = interior_gap(guard, q, v)
    assert len(seen) == 30
    np.testing.assert_allclose(seen[7], [0.05, 0.01])
    assert gap == pytest.approx(0.001) and at == pytest.approx(0.02)


@pytest.mark.skipif(
    not STROKES.is_file(), reason="Requires the original pre-installation practice records"
)
def test_missed_cargo_intersection_causes_veto_without_extra_ticks():
    t = next(r for r in sampling.tasks("cargo") if r["case"] == 27 and r["step_us"] == 5000)
    u = adapt(
        t["request"], t["scene"], seed=t["seed"], noise=t["noise"], adviser=sampling.guide("interior")
    )
    previews = [s["preview"] for s in u.feedback if "preview" in s]
    assert [s.get("kept") for s in previews] == ["interior_clearance"] * 3 + [None]
    first = previews[0]
    assert first["interior_at_s"] == pytest.approx(85.19)
    assert first["sampled_gap_m"] > 0.020 and first["interior_gap_m"] < -0.004
    assert first["revised_deg"] < first["predicted_deg"]
    proof = u.report["weftlark"]
    assert proof["outcome"] == "success" and proof["physical_outcome"] == "unknown"
    measurements = proof["assessment"]["metrics"]
    assert measurements["box_gap_capped_m"] > 0.015
    assert measurements["cutoff_s"] == pytest.approx(90.0)
