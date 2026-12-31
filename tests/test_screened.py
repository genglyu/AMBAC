"""Budgeted comparison, with goals held out from both practice and the exploratory test."""

from collections import Counter
from types import SimpleNamespace

import numpy as np
import pytest

from ambac.twin.control import screened
from ambac.twin.control.adaptive.path import Motion
from ambac.twin.control.gate import digest
from ambac.twin.control.retained import DATA as BANK_DATA
from ambac.twin.control.retained import load_bank, proposer, repertoire
from scripts.conference.learning import screen, tasks


def choice(ticks, error=0):
    if ticks is None:
        return None, {"skipped": "outside_grant"}
    record = dict(corrections=[{"error_deg": error, "gap_deficit_m": 0.0}])
    return Motion(np.zeros((4, 3)), np.ones(4), ticks), record


@pytest.mark.parametrize(
    "old,new,expected",
    [
        ((284,), (659,), ["catalogue", "catalogue"]),
        ((293,), (282,), ["practice", "catalogue"]),
        ((20,), (20,), ["catalogue", "catalogue"]),
        ((30,), (29, 1.0), ["catalogue", "catalogue"]),
        ((30, 0.3), (58,), ["practice", "catalogue"]),
        ((None,), (25,), ["practice", "practice"]),
        ((82,), (None,), ["catalogue", "catalogue"]),
        ((None,), (None,), []),
    ],
)
def test_budget(old, new, expected):
    candidates = dict(catalogue=choice(*old), practice=choice(*new))
    jobs = screened.shortlist(candidates, SimpleNamespace(t=0.24), True)
    assert [job[0] for job in jobs] == expected
    for name, path, motion, record in jobs:
        assert candidates[name][0] is path and candidates[name][1] is record
        assert motion.count >= path.count
    if len(expected) == 2 and expected[0] != expected[1]:
        assert all(path is motion for _, path, motion, _ in jobs)


def test_exclude_large_residual_neighbours():
    state = SimpleNamespace(t=0.24)
    invalid = dict(catalogue=choice(25, 0.101), practice=choice(20, 0.21))
    assert not screened.shortlist(invalid, state, False)
    assert screened.shortlist(invalid, state, True)[0][0] == "catalogue"
    mixed = invalid | dict(practice=choice(30, 0.099))
    assert screened.shortlist(mixed, state, False)[0][0] == "practice"


@pytest.mark.skipif(
    not (BANK_DATA / "bank-local.json.gz").is_file(),
    reason="Requires the original paired practice archive",
)
def test_path_must_be_bound_to_retrieved_goal():
    job = tasks.design()["nearby", "large", 45]["request"]
    bank = load_bank("large")
    book = proposer(bank, job, screen=True)
    assert book.variant == "screen" and type(book) is screened.Screened
    assert book.practice == book.proposed.practice
    assert book.record()["vehicle"] == job["state"]["vehicle"]
    estimate = SimpleNamespace(body=SimpleNamespace(craft=SimpleNamespace(name=book.vehicle)))
    with pytest.raises(ValueError, match="different goal"):
        book.suggest(estimate, None, None, None, np.asarray(book.goal_deg) * 0.99)
    estimate.body.craft.name = "rx78"
    with pytest.raises(ValueError, match="different goal"):
        book.suggest(estimate, None, None, None, np.asarray(book.goal_deg))
    with pytest.raises(ValueError, match="Unrecognized"):
        screened.prepare(repertoire(), bank, job, variant="copy")
    with pytest.raises(ValueError, match="21"):
        screened.prepare(repertoire(), bank, job | {"goal": {"relative_rotvec_deg": [10, 0, 0]}})
    case = tasks.design()["sphere", "local", 0]
    with pytest.raises(ValueError, match="single-arm"):
        proposer(load_bank("local"), case["request"], screen=True)


@pytest.mark.skipif(
    not (BANK_DATA / "bank-large.json.gz").is_file(),
    reason="Requires the original large practice archive",
)
def test_screen_uses_no_private_label():
    item = tasks.design()["nearby", "large", 30]
    bank = load_bank("large")
    books = [screened.prepare(repertoire(), bank, item["request"], variant=m) for m in screened.MODES]
    assert len({digest(b.record()) for b in books}) == len(books)
    assert books[0].proposed is None
    assert books[1].record()["source"] == books[2].record()["source"]
    assert not any(k in b.record() for b in books for k in ("scene", "limbs", "mass_kg", "seed"))
    assert all(b.record()["review_limit"] == 2 for b in books)


def test_fresh_screen_tasks():
    previous = {digest(t["request"]["goal"]) for t in tasks.design().values()}
    fresh = screen.design()
    selected = {digest(t["request"]["goal"]) for t in fresh}
    assert not previous.intersection(selected)
    assert len(fresh) == len(selected) == 360
    strata = Counter()
    orders = Counter()
    for t in fresh:
        v = t["request"]["state"]["vehicle"]
        a = np.linalg.norm(t["request"]["goal"]["relative_rotvec_deg"])
        assert 22 <= a <= 28 or 32 <= a <= 38
        strata[t["suite"], t["family"], v, a > 30] += 1
        order = screen.schedule(t)
        assert set(order) == set(screened.MODES)
        orders[tuple(order)] += 1
    assert len(strata) == 36 and set(strata.values()) == {10}
    assert len(orders) == 6
