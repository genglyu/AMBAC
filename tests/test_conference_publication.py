"""Offline paper checks. The rendering workstation and TeX are not needed for these tests."""

from contextlib import nullcontext
from copy import deepcopy

import pytest

from scripts.conference import publication as p
from scripts.conference.media import OUT, pack, read


def test_complete_pdf_pair_and_verified_sources():
    p.check()
    index = read(p.LIST)
    assert len(index["attachments"]) >= 162
    assert all(
        k in index["attachments"]
        for k in (
            "supply.csv",
            "budget.csv",
            "reversal.csv",
            "data/fuel_audit.json",
            "data/learning/screen.json.gz",
            "data/flight_survey.json",
            "power_transfer.csv",
            "turn_split.csv",
            "data/delegated.json",
            "data/selection.json",
            "data/servo/timing.json.gz",
            "data/turn_split.json",
            "AMBAC.json",
            "AMBAC-short.json",
        )
    )
    books = index["articles"]
    for name, figs, tab, eq, ref in [("AMBAC.pdf", 56, 14, 80, 35), ("supplement.pdf", 8, 12, 41, 0)]:
        entry = books[name]
        assert (len(entry["figures"]), entry["tables"], entry["equations"], entry["references"]) == (
            figs,
            tab,
            eq,
            ref,
        )
        assert entry["sections"]
        with (OUT / name).open("rb") as f:
            assert f.read(5) == b"%PDF-"
            f.seek(-40, 2)
            assert b"%%EOF" in f.read()
    charts = [v for b in books.values() for v in b["figures"].values()]
    assert sum(c["labels"] for c in charts) == 3556
    assert sum(len(c["views"]) for c in charts) == 169
    assert len(set(p.figures_tex("main") + p.figures_tex("supplement"))) == 64
    body = books["AMBAC.pdf"]
    assert "split" in body["figures"] and "budgets" in body["figures"]


@pytest.mark.parametrize("change", ["source", "dataset", "book", "page", "label"])
def test_detect_stale_edition(change, tmp_path, monkeypatch):
    pub = read(p.LIST)
    doc = pub["articles"]["AMBAC.pdf"]
    if change == "source":
        del pub["sources"]["scripts/conference/paper/rotation.tex"]
    elif change == "dataset":
        del pub["attachments"]["data/selection.json"]
    elif change == "book":
        doc["sha256"] = "a" * 64
    elif change == "page":
        doc["sections"]["joint"]["page"] = 0
    else:
        doc["figures"]["split"]["label"] = doc["figures"]["gains"]["label"]
    tmp = tmp_path / "wrong.json"
    pack(tmp, pub)
    monkeypatch.setattr(p, "LIST", tmp)
    with pytest.raises(ValueError):
        p.check()


def test_reject_colliding_or_truncated_labels():
    rec = dict(
        name="test",
        w=100,
        h=110,
        labels=[
            dict(box=[5, 7, 15, 17], size=19, label="甲"),
            dict(box=[60, 9, 70, 21], size=21, label="乙"),
        ],
    )
    assert p.check_labels(rec) == 2
    for params in [
        dict(box=[8, 8, 21, 22]),
        dict(box=[95, 92, 105, 105]),
        dict(size=12),
        dict(label=""),
    ]:
        x = deepcopy(rec)
        x["labels"][1].update(params)
        with pytest.raises(ValueError):
            p.check_labels(x)


def test_partial_camera_render_cannot_lose_sibling_views(monkeypatch, tmp_path):
    pytest.importorskip("playwright")
    from scripts.conference import plates

    def make(page, planned, stage):
        for name in planned:
            (stage / (name + ".png")).write_bytes(str(planned[name]).encode())
        pack(stage / "plates.json", {k: dict(spec=v) for k, v in planned.items()})

    monkeypatch.setattr(plates, "studio", nullcontext)
    monkeypatch.setattr(plates, "stills", make)
    plates.render_group(tmp_path, {"a": {"t": 1}, "b": {"t": 2}})
    old = (tmp_path / "b.png").read_bytes()
    plates.render_group(tmp_path, {"a": {"t": 3}}, partial=True)
    assert read(tmp_path / "plates.json") == {"a": {"spec": {"t": 3}}, "b": {"spec": {"t": 2}}}
    assert read(tmp_path / "views.json") == {"a": {"t": 3}, "b": {"t": 2}}
    assert (tmp_path / "b.png").read_bytes() == old
    monkeypatch.setattr(
        plates, "stills", lambda page, planned, stage: make(page, {"d": {"t": 5}}, stage)
    )
    with pytest.raises(ValueError, match="Rendered view"):
        plates.render_group(tmp_path, {"a": {"t": 4}}, partial=True)
    assert read(tmp_path / "plates.json")["a"]["spec"]["t"] == 3
