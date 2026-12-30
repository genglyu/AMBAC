"""Every scheduled action needs its own observations, grant, receipts and exit."""

from collections import Counter
from copy import deepcopy

import pytest

pytest.importorskip("casadi")

from ambac.twin.control import scheduled
from ambac.twin.control.gate import ControlError, series_digest
from ambac.twin.control.packet import words
from scripts.conference import delegated as d
from scripts.conference.media import read


@pytest.fixture(scope="module")
def rows():
    return d.validate(read(d.PATH))


def test_complete_grants_match_selected_bank_and_have_no_device_evidence(rows):
    live = rows[:130]
    assert len(rows) == 134
    assert Counter(r["choice"]["mode"] for r in live) == dict(limbs=47, jets=15, both=68)
    assert sum(r["writes"] for r in live) == 6058
    assert sum(r["events"] for r in live) == 5 * 6058 + 130 * 7
    assert all(r["physical_outcome"] == "unknown" for r in rows)
    assert all(r["outcome"] == "success" and r["acks"] == r["writes"] == r["samples"] for r in live)
    assert all(r["measured"] == r["forecast"] for r in live)
    assert len({r["model"] for r in live}) == 5
    assert sum(r["choice"]["source"].startswith("spline/") for r in live) == 1


def test_four_refusals_leave_no_inferred_duration_or_exit_evidence(rows):
    attempts = rows[-4:]
    assert [r["writes"] for r in attempts] == [0, 12, 28, 56]
    assert [r["requests"] for r in attempts] == [0, 0, 0, 1]
    assert all(r["outcome"] == "unknown" and r["assessment"] is None for r in attempts)
    assert len({r["program"] for r in attempts + [rows[42]]}) == 1
    assert len({r["run"] for r in attempts + [rows[42]]}) == 5


@pytest.mark.parametrize(
    "field,value",
    [
        ("measured", "f" * 64),
        ("acks", 0),
        ("requests", 1),
        ("outcome", "unknown"),
        ("samples", 0),
        ("uncertain", True),
        ("physical_outcome", "success"),
        ("assessment", None),
    ],
)
def test_no_pass_on_changed_evidence(rows, field, value):
    r = deepcopy(rows[0])
    r[field] = value
    with pytest.raises(ValueError):
        d.check(next(d.design()), r)


@pytest.mark.parametrize(
    "field,value",
    [
        ("hold_rate_deg_s", 0.002),
        ("hold_speed_m_s", 0.0001),
        ("unpowered", False),
        ("coast_samples", 4800),
    ],
)
def test_exit_pose_alone_is_insufficient(rows, field, value):
    r = deepcopy(rows[0])
    r["assessment"]["metrics"][field] = value
    with pytest.raises(ValueError):
        d.check(next(d.design()), r)


def test_no_extra_write_or_early_coast_evidence():
    vals = {"levels_N": [1.0]}
    values = [1, 0, 0, 1, *words(vals)]
    ticks = d.DT

    def e(op, t=0, **kw):
        return dict(packet=dict(event=dict(op=op, at_ns=str(t), **kw)))

    end = ticks + 2_000_000_000
    events = [
        e("configure"),
        e("delegate"),
        e("tick"),
        e("observe", sample=1),
        dict(e("propose", sample=1, seq=1, values=values), data=vals),
        dict(
            e("commit", seq=1),
            reply=dict(result=dict(write=dict(seq=1, ends_ns=str(ticks), values=values))),
        ),
        e("ack", ticks, seq=1),
        e("tick", ticks),
        e("finish", ticks),
        e("effect", end),
        e("verify", end),
        e("exit", end),
    ]
    d.timeline(events, 1, None)
    for bad in (
        events + [e("commit")],
        events[:-1] + [e("exit", ticks)],
        events[:4] + [dict(events[4], data={})] + events[5:],
    ):
        with pytest.raises(ValueError):
            d.timeline(bad, 1, None)


def test_reject_different_measured_series_before_verification():
    with pytest.raises(ControlError, match="Trajectory"):
        scheduled.identical(None, dict(t=[1.0]), {}, series_digest(dict(t=[0.0])))


@pytest.mark.parametrize("power", [0, -1, True, float("nan"), float("inf")])
def test_reject_bad_power_before_preflight(power):
    with pytest.raises(ValueError, match="power"):
        scheduled.execute("ball", 8, "both", {}, power_kw=power)


@pytest.mark.parametrize("axis", [-1, 26, 8.0, True])
def test_nominal_protocol_cannot_select_another_task_by_index(axis):
    with pytest.raises(ValueError, match="axis"):
        scheduled.execute("ball", axis, "both", {})
