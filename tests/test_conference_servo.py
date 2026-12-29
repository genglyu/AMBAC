"""Independent geometry and provenance checks for paired servo timings."""

from copy import deepcopy

import numpy as np
import pytest

from ambac.twin.control.adaptive.body import calibrated
from ambac.twin.control.adaptive.deform import TrimClearance
from scripts.conference import servo_summary, servo_time
from scripts.conference.media import read


def test_closed_loop_timings_recompute():
    rec = servo_summary.read_record()
    ref = read(servo_summary.DATA / "servo.json")
    q = servo_summary.report(rec)
    assert q == {k: v for k, v in ref.items() if k not in ("schema", "sha256")}
    assert q["recordings"] == 933 and q["writes"] == 1175085
    assert q["all"]["n"] == 3604
    assert q["all"]["filtered"]["late"] == 109
    assert q["by_remaining"]["120"]["filtered"]["late"] == 109
    assert q["decisions"]["interior_clearance"] == 56


@pytest.mark.parametrize("key", ["seed", "command", "order", "time", "preview"])
def test_unpaired_revisions_and_measurements_fail(key, monkeypatch):
    # Use a one-row fixture to exercise the same checks without rescanning all studies.
    s = servo_summary.read_record()
    row = deepcopy(s["results"][0])
    rec = s | dict(results=[row])
    original = next(servo_time.tasks())
    monkeypatch.setattr(servo_time, "tasks", lambda: iter([original]))
    if key == "seed":
        rec["seed"] += 1
    elif key == "command":
        row["commands"] = "0" * 64
    else:
        a = row["paired"][0]
        if key == "order":
            a["first"] = 1 - a["first"]
        if key == "time":
            a["ns"][1] = 0
        if key == "preview":
            a["review"] = "7" * 64
    with pytest.raises(ValueError):
        servo_summary.report(rec)


@pytest.mark.parametrize("name", ["oggo_ms_rcs", "zeong_ms_wire", "ball_ms_crown"])
def test_discard_only_inactive_contact_gradients(name):
    b = calibrated(name, ("left_arm",))
    guard = TrimClearance(b)
    rng = np.random.default_rng(14)
    nominal = b.craft.q
    count = 0
    for q in [nominal, *(nominal + rng.normal(0, 0.9, len(nominal)) for _ in range(128))]:
        full = list(servo_time.all_gradients(guard, q))
        limits = [None, 0.045, 0.1, 0.008, 0, -0.02] + [x for x, _ in full[:2]]
        count += len(full)
        for cutoff in limits:
            expected = [(d, v) for d, v in full if cutoff is None or d < cutoff]
            got = list(guard.geometry(q, cutoff))
            assert len(expected) == len(got)
            for (d, v), (e, u) in zip(expected, got, strict=True):
                assert d == e
                np.testing.assert_array_equal(u, v)
    assert count > 0
