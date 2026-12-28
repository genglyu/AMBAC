"""Inputs shipped in the private checkout, independent of generated results."""

# ruff: noqa: E402
from hashlib import sha256
from zipfile import ZipFile

import pytest

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.ms_cargo import OUT, equipment, proxies
from ambac.twin.ms_inputs import SHIELD_HASH, SHIELD_MEMBER, TREE_ID, UNPACKED, fingerprint, models_at
from ambac.twin.ms_model import measurements
from ambac.twin.ms_scan import scan
from ambac.twin.ms_trials import read


def test_read_directory_or_zip(tmp_path):
    dest = tmp_path / "body"
    (dest / "models").mkdir(parents=True)
    member = "models/example.glb"
    payload = b"placeholder"
    (dest / member).write_bytes(payload)
    archive = tmp_path / "local.zip"
    with ZipFile(archive, "w") as z:
        z.writestr(member, payload)
    for path in (dest, archive):
        with models_at(path) as inputs:
            assert inputs.namelist() == [member]
            assert inputs.read(member) == payload
    old = fingerprint(dest)
    (dest / member).write_bytes(b"changed")
    assert fingerprint(dest) != old
    with models_at(dest) as inputs, pytest.raises(ValueError):
        inputs.read("../local.zip")


@pytest.mark.skipif(not UNPACKED.is_dir(), reason="Unpacked inputs stay outside the numerical export")
def test_unpacked_checkout_round_trip():
    assert fingerprint(UNPACKED) == TREE_ID
    assert scan(UNPACKED) == measurements()
    with models_at(UNPACKED) as src:
        assert len(src.namelist()) == 23
        assert sha256(src.read(SHIELD_MEMBER)).hexdigest() == SHIELD_HASH
        for name in ("rx78", "zaku"):
            saved = read(OUT / name / "registration.json")
            assert sha256(src.read(saved["member"])).hexdigest() == saved["sha256"]
            reg, items = equipment(UNPACKED, name)
            assert reg["socket"] == saved["socket"]
            for item in items.values():
                if item.meta["rigid"]:
                    expected = saved["items"][item.name]["boxes"]
                    for box, ref in zip(proxies(item), expected, strict=True):
                        for field in ("size", "center", "mass"):
                            assert box[field] == pytest.approx(ref[field])
