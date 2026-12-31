"""Check the boundary between a free-turn preview, an estimate and a command."""

import json
from dataclasses import replace

import numpy as np
import pytest

from ambac.twin import ROOT
from ambac.twin.control.adaptive import execution
from ambac.twin.control.adaptive.body import Body, Fixture, Sample, calibrated
from ambac.twin.control.adaptive.path import PathBook
from ambac.twin.control.adaptive.preview import HORIZONS, Preview
from ambac.twin.control.adaptive.reconstruction import derive, load_channels
from ambac.twin.control.gate import file_digest
from ambac.twin.controller import adapt
from scripts.study.adaptive_reconstruction import audit, check_commands


@pytest.fixture(scope="module")
def advisor(shape_files):
    return PathBook.read(shape_files[0], anticipate=True)


@pytest.fixture(scope="module")
def corrected(advisor):
    def read(key):
        return json.loads((ROOT / "examples/weftlark" / (key + ".json")).read_text())

    return adapt(
        read("optical_turn"),
        read("optical_loss.scene"),
        seed=100,
        noise=read("sensors"),
        adviser=advisor,
    )


def test_refit_is_an_isolated_prediction(corrected):
    proof = corrected.report["weftlark"]
    assert proof["outcome"] == "success" and proof["physical_outcome"] == "unknown"
    assert proof["assessment"]["metrics"]["box_gap_capped_m"] > 0.015
    reviews = [r["preview"] for r in corrected.feedback if "preview" in r]
    # This compact turn has fewer than 120 ticks after the observation window.
    assert tuple(p["remaining"] for p in reviews) == tuple(h for h in HORIZONS if h <= 72)
    assert all(a["samples"] < b["samples"] for a, b in zip(reviews, reviews[1:], strict=False))
    assert reviews[0]["at_s"] == pytest.approx(1.60)
    assert reviews[0]["delta_kg"]["fore_l"] == pytest.approx(0.469, abs=0.01)
    assert reviews[0]["applied"]
    for p in reviews:
        if p["applied"]:
            assert p["revised_deg"] < p["predicted_deg"]
            assert 0 < p["maximum_rad"] <= 0.0200001
            assert p["sampled_gap_m"] >= 0.008
        else:
            assert p["kept"] in {"small_error", "outside_limits", "no_gain"}


def test_channel_reconstruction_redoes_each_preview(corrected, advisor, tmp_path, monkeypatch):
    folder = tmp_path / "restored"
    corrected.save(folder)
    proof = corrected.report["weftlark"]
    job, raw = load_channels(folder)
    assert not any(
        field in json.dumps(raw) for field in ("scene", "delta_kg", "preview", "hull", "fraction")
    )

    def forbidden(*args, **kwargs):
        raise AssertionError("Private simulation or real execution during replay")

    for name in ("scene_body", "Instruments", "AdaptiveSession"):
        monkeypatch.setattr(execution, name, forbidden)
    result = derive(job, raw, adviser=advisor)
    assert result.previews == [r["preview"] for r in corrected.feedback if "preview" in r]
    path = folder / "weftlark.jsonl.gz"
    assert check_commands(result, path, proof["run"]) == proof["writes"]
    status = dict(
        method="anticipate", run=proof["run"], outcome=proof["outcome"], evidence=file_digest(path)
    )
    src = folder / "feedback.json"
    data = json.loads(src.read_text())
    next(d for d in data if "preview" in d)["preview"]["delta_kg"]["fore_l"] += 1
    src.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="optical correction"):
        audit((folder, status), memory=None, adviser=advisor)


def test_no_fit_on_repeated_frames_or_external_forcing():
    model = calibrated("ball")
    with pytest.raises(ValueError, match="isolated"):
        Preview(
            Body(model.craft, Fixture("push", "fore_r", (0.0, 1.0, 0.0), 2.0, 200.0, 10.0), mass=200.0)
        )
    body = Body(model.craft, damage=("hull", 0.10))
    state = Sample.read(body.d)
    observer = Preview(body)
    for i in range(40):
        observer.observe(replace(state, t=i * 0.04))
    copy, changes = observer.estimate()
    assert changes == {}
    np.testing.assert_array_equal(copy.m.body_mass, body.m.body_mass)
    assert not np.shares_memory(copy.m.body_mass, body.m.body_mass)


@pytest.mark.parametrize(
    "options", [dict(keep_inertia=True), dict(anticipate=True, deform=False), dict(anticipate=1)]
)
def test_reject_incompatible_prediction_options(options, shape_files):
    with pytest.raises(ValueError):
        PathBook.read(shape_files[0], **options)
