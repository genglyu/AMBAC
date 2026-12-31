"""Sensor-only shape repair, isolation of the branch and positive coast evidence."""

import json
from copy import deepcopy
from dataclasses import replace

import numpy as np
import pytest

from ambac.twin import ROOT
from ambac.twin.control.adaptive import execution
from ambac.twin.control.adaptive.body import PERIOD, Sample, calibrated
from ambac.twin.control.adaptive.deform import bounded_step
from ambac.twin.control.adaptive.identify import InsufficientEvidence, reconstruct
from ambac.twin.control.adaptive.path import MAX_TICKS, Motion, PathBook
from ambac.twin.control.adaptive.reconstruction import derive, load_channels
from ambac.twin.control.gate import replay
from ambac.twin.controller import adapt
from scripts.conference.optical import BOOK, tasks
from scripts.study.adaptive_reconstruction import check_commands


def example(name):
    return json.loads((ROOT / "examples/weftlark" / (name + ".json")).read_text())


@pytest.fixture(scope="module")
def book(shape_files):
    return PathBook.read(shape_files[0])


@pytest.fixture(scope="module")
def turn(book):
    return adapt(
        example("optical_turn"),
        example("optical_loss.scene"),
        seed=100,
        noise=example("sensors"),
        adviser=book,
    )


def test_survey_alone_and_last_interval_held_out(turn):
    r = turn.report
    e = r["estimate"]
    obs = turn.observations
    assert obs["travel"] is True
    assert not any(k in json.dumps(obs) for k in ("fraction", "mass_kg", "fore_l", "scene", "qvel"))
    assert (e["joint_fit_frames"], e["joint_check_frames"]) == (41, 8)
    assert e["part"] == "fore_l" and e["loss_fraction"] == pytest.approx(0.10, abs=0.001)
    refit = reconstruct(obs).record
    assert {k: v for k, v in e.items() if k != "fit_ms"} == {
        k: v for k, v in refit.items() if k != "fit_ms"
    }
    corrupted = deepcopy(obs)
    corrupted["frames"][-1]["angle_rad"][0] += 0.002
    with pytest.raises(InsufficientEvidence):
        reconstruct(corrupted)
    assert turn.report["estimate"] == e


def test_trajectory_from_stripped_channels_never_reads_private_scenes(turn, book, tmp_path, monkeypatch):
    folder = tmp_path / "replay"
    turn.save(folder)
    r = turn.report
    proof = r["weftlark"]
    assert replay(folder) == proof
    assert proof["physical_outcome"] == "unknown" and proof["outcome"] == "success"
    assert proof["writes"] == proof["acknowledgements"] == 168
    job, raw = load_channels(folder)
    assert not any(
        k in json.dumps(raw)
        for k in ("adviser", "fore_l", "mass", "qvel", "scene", "estimate", "change_Nm")
    )

    def forbidden(*args, **kwargs):
        raise AssertionError("A proposal replay accessed the private plant or wrote a command")

    monkeypatch.setattr(execution, "scene_body", forbidden)
    monkeypatch.setattr(execution, "AdaptiveSession", forbidden)
    monkeypatch.setattr(execution, "Instruments", forbidden)
    rebuilt = derive(job, raw, adviser=book)
    assert rebuilt.selected == r["selected"]
    assert rebuilt.adviser == r["adviser"]
    assert check_commands(rebuilt, folder / "weftlark.jsonl.gz", proof["run"]) == proof["writes"]


def test_predicted_reserve_separate_from_measured_evidence(turn):
    p = turn.plan["predictions"][0]
    assert p["metrics"]["interleaved_gap_capped_m"] >= 0.008
    r = turn.report["weftlark"]["assessment"]["metrics"]
    assert r["box_gap_capped_m"] > 0 and r["coast_samples"] == 401
    assert "interleaved_gap_capped_m" not in r
    z = turn.series
    coast = z["t"] >= r["cutoff_s"] - 1e-8
    assert coast.sum() == 401 and not z["tau"][coast].any()
    assert not z["u"].any()


def test_unprotected_trim_fails_even_though_the_hull_stopped(book):
    ablation = replace(book, protect=False, dense=False, travel=False)
    t = adapt(
        example("optical_turn"),
        example("optical_loss.scene"),
        noise=example("sensors"),
        seed=100,
        adviser=ablation,
    )
    proof = t.report["weftlark"]
    audit = proof["assessment"]
    assert proof["outcome"] == "failure"
    assert "constraints.registered_boxes" in audit["failed"]
    assert audit["metrics"]["target_error_deg"] < 0.001
    assert audit["metrics"]["box_gap_capped_m"] < -0.009
    assert not t.report["adviser"]["trim_clearance"]


@pytest.mark.skipif(not BOOK.is_file(), reason="Requires the original pre-installation practice records")
def test_dense_grid_finds_the_zeong_crossing():
    item = next(row for row in tasks("panel") if row["case"] == 17 and row["step_us"] == 2500)
    observations = []
    for dense in (False, True):
        # Freeze the accelerometer fit to isolate the geometric change.
        b = replace(PathBook.read(BOOK), dense=dense, travel=False)
        trial = adapt(
            item["request"],
            item["scene"],
            noise=item["noise"],
            seed=item["seed"],
            adviser=b,
            step=0.0025,
        )
        proof = trial.report["weftlark"]
        observations.append((proof["outcome"], proof["assessment"]["metrics"]["box_gap_capped_m"]))
    assert observations[0][0] == "failure" and observations[0][1] < -0.002
    assert observations[1][0] == "success" and observations[1][1] > 0.008


@pytest.mark.parametrize("fault", ["extra", "shape", "clock", "wrong_id", "legacy", "foreign"])
def test_shape_book_rejects_foreign_or_incomplete_entries(tmp_path, fault, shape_files):
    raw = json.loads(shape_files[0].read_text())
    if fault == "legacy":
        del raw["catalogue_sha256"]
    if fault == "foreign":
        raw["catalogue_sha256"] = "1" * 64
    row = raw["trajectories"]["ball-08"]
    if fault == "extra":
        row["torque_Nm"] = [0] * 6
    if fault == "shape":
        row["offsets_rad"][0][1] = 8
    if fault == "clock":
        row["clock_coefficients"][0] = 0
    if fault == "wrong_id":
        raw["trajectories"]["ball-33"] = raw["trajectories"].pop("ball-08")
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps(raw))
    with pytest.raises(ValueError):
        PathBook.read(bad)


def test_closest_step_respects_inequality_and_hard_limit_rows():
    x = np.zeros((1, 5))
    j = np.eye(3, 5)
    norm = np.array([[0, 0, 0, 1, 1]])
    step = bounded_step(
        x,
        np.eye(1),
        j,
        np.array([0.1, 0.1, -0.1]),
        (norm, np.array([0.4])),
        np.full(5, -1.0),
        np.array([1, 1, 1, 1, 0.05]),
    )
    np.testing.assert_allclose(step[0], [-0.1, -0.1, 0.1, 0.35, 0.05], atol=2e-7)


def test_alternate_clock_cannot_renew_a_lease(book):
    b = calibrated("ball")
    state = Sample.read(b.d)
    name, i, k, c = book.entries[8]
    assert name == b.craft.name and i == 8 and not k.flags.writeable
    motion = Motion(k, c, 100)
    backup = motion.slower(state)
    assert backup.count > motion.count and backup.trim > motion.trim
    assert backup.name != motion.name
    assert motion.slower(replace(state, t=(MAX_TICKS - 100) * PERIOD)) is None


@pytest.mark.parametrize("fault", ["layout", "order", "duplicate", "legacy", "foreign"])
def test_periodic_book_rejects_wrong_signature(fault, tmp_path, shape_files):
    data = json.loads(shape_files[1].read_text())
    if fault == "legacy":
        del data["catalogue_sha256"]
    if fault == "foreign":
        data["catalogue_sha256"] = "1" * 64
    data["strokes"] = data["strokes"][:1]
    r = data["strokes"][0]
    if fault == "layout":
        r["layout"][1] = 10**8
    if fault == "order":
        r["joints"].reverse()
    if fault == "duplicate":
        data["strokes"].append(r)
    dest = tmp_path / "bad.json"
    dest.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        PathBook.read(shape_files[0], strokes=dest)
