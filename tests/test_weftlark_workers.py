"""Forecast workers can rank inferred branches only. Serial reconstruction remains independent."""

from dataclasses import replace

import pytest

from ambac.twin.control.adaptive.body import calibrated
from ambac.twin.control.adaptive.experience import practice
from ambac.twin.control.adaptive.identify import InsufficientEvidence
from ambac.twin.control.adaptive.parallel import InferredModel
from ambac.twin.controller import ForecastPool, adapt
from scripts.study.adaptive_control import cases
from scripts.study.adaptive_workers import strong_push, summarize, visit


@pytest.fixture(scope="module")
def pool():
    with ForecastPool(3, ("rx78",)) as handle:
        assert handle.setup_ms > 0
        yield handle


@pytest.mark.parametrize("count", [0, 1, 7, True, 2.5])
def test_only_bounded_workers(count):
    with pytest.raises(ValueError):
        ForecastPool(count)


@pytest.mark.parametrize("vehicle", ["rx78", "zaku", "ball", "oggo", "zeong"])
def test_new_model_per_prediction_and_exact_calibration(vehicle):
    missing = ("left_arm", "right_leg") if vehicle in ("rx78", "zaku") else ("left_arm",)
    original = calibrated(vehicle, missing)
    snapshot = InferredModel.freeze(original)
    assert snapshot.missing == missing
    a, b = snapshot.instantiate(), snapshot.instantiate()
    assert a.xml == b.xml == original.xml
    assert a.m is not b.m and a.d is not b.d and a.m is not original.m
    with pytest.raises(ValueError, match="mismatch"):
        replace(snapshot, fingerprint="0" * 64).instantiate()


def test_workers_have_to_start_first():
    case = strong_push()
    with pytest.raises(ValueError, match="context manager"):
        adapt(case["job"], case["scene"], pool=ForecastPool(2))


@pytest.mark.parametrize("mode", ["review", "cold"])
def test_all_batches_match_serial_simulation_and_reconstruction(pool, mode, tmp_path):
    case = strong_push() | {"seed": 1797} if mode == "review" else cases(20261230, 6, 16)["holdout"][32]
    pair = visit(case | dict(mode=mode), tmp_path, ["after", "before"], None, pool, [])
    results = summarize([pair])
    assert pair["after"]["run"] != pair["before"]["run"]
    for k in ("before", "after"):
        assert results[k]["completed"] == 1
        assert results[k]["replans"] == int(mode == "review")
        assert results[k]["predictions"] == (12 if mode == "review" else 6)
        assert results[k]["frame_to_advice_ms"][0] >= results[k]["decision_ms"][0] > 0


def test_single_branch_stays_local_with_the_same_memory(pool, monkeypatch):
    case = cases(20261230, 6, 16)["holdout"][32]

    def run(**options):
        return adapt(case["job"], case["scene"], seed=case["seed"], noise=case["noise"], **options)

    memory = practice(practice(None, run()), run())
    local = run(memory=memory)
    assert local.report["forecasts"] == 1
    monkeypatch.setattr(pool, "predict", lambda *args: pytest.fail("unexpected numerical worker"))
    shared = run(memory=memory, pool=pool)
    assert shared.report["forecasts"] == 1
    assert shared.report["weftlark"]["series_sha256"] == local.report["weftlark"]["series_sha256"]


@pytest.mark.parametrize("bad", ["absent", "mixed", "exception", "model"])
def test_no_advice_or_extra_write_on_broken_forecast(pool, monkeypatch, bad):
    case = strong_push()
    if bad == "model":
        freeze = InferredModel.freeze
        monkeypatch.setattr(
            InferredModel, "freeze", lambda body: replace(freeze(body), fingerprint="0" * 64)
        )
    else:

        def answers(*args, **kwargs):
            if bad == "exception":
                raise TimeoutError
            return [] if bad == "absent" else [("unrelated", {})]

        monkeypatch.setattr(pool._executor, "map", answers)
    with pytest.raises(InsufficientEvidence, match="forecast batch") as stopped:
        adapt(case["job"], case["scene"], noise=case["noise"], seed=case["seed"], pool=pool)
    summary = stopped.value.execution.summary
    assert summary["outcome"] == "unknown" and summary["cause"] == "revoked"
    assert summary["writes"] == summary["acknowledgements"] == 6
