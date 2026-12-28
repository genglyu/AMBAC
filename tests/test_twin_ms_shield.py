"""Measured left-arm attachment and independent checks of the frontal projection."""

# ruff: noqa: E402
from dataclasses import replace
from shutil import copyfile
from zipfile import ZipFile

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import fk
from ambac.twin.condition import assemble
from ambac.twin.ms_armed import OUT, Trial
from ambac.twin.ms_inputs import SHIELD_MEMBER, SHIELD_ORIGINAL, UNPACKED, models_at
from ambac.twin.ms_playback import armed_samples
from ambac.twin.ms_shield import projected, registered, survey
from ambac.twin.ms_trials import read


@pytest.mark.skipif(not UNPACKED.is_dir(), reason="The local numerical export omits the meshes")
def test_shield_and_carrier_registration(tmp_path):
    meta, v, faces = registered(UNPACKED)
    assert meta["member"] == SHIELD_MEMBER and meta["elbow"] == 14 and meta["socket"] == 21
    assert v.shape == (646, 3) and faces.shape == (424, 3)
    assert meta["connector_count"] == 25
    assert meta["connector_radius_m"] == pytest.approx(0.32515, abs=1e-5)
    np.testing.assert_allclose(np.ptp(v, axis=0), [4.71398, 1.55908, 10.01068], atol=1e-5)
    np.testing.assert_allclose(v.min(0) + v.max(0), 0, atol=1e-10)
    np.testing.assert_allclose(meta["pin_m"], [0, 0.85, -1.71579], atol=1e-5)
    front = meta["adapter"]["center"][1] + 0.5 * meta["adapter"]["size"][1]
    assert min(v[:, 1]) + meta["center_m"][1] - front == pytest.approx(0.02)
    with pytest.raises(ValueError, match="recessed"):
        survey(UNPACKED, offset=0.1)
    src = tmp_path / SHIELD_ORIGINAL
    src.parent.mkdir()
    copyfile(UNPACKED / SHIELD_MEMBER, src)
    with models_at(tmp_path) as alias:
        assert alias.namelist() == [SHIELD_MEMBER]
        assert alias.read(SHIELD_MEMBER) == src.read_bytes()
    bundle = tmp_path / "local.zip"
    with ZipFile(bundle, "w") as z:
        z.write(src, SHIELD_ORIGINAL)
    with models_at(bundle) as alias:
        assert alias.namelist() == [SHIELD_MEMBER]
        assert alias.read(SHIELD_MEMBER) == src.read_bytes()


def test_frontal_projection_excludes_rear_and_duplicate_hits():
    # Depth of the sloping plane increases with y. Half the window is forward.
    v = np.array([[1.18 + y, y, z] for y in (-2.0, 2.0) for z in (0.0, 5.0)])
    f = np.array([[0, 2, 3], [3, 0, 1]])
    for step in (0.01, 0.005):
        mask = projected(v, np.tile(f, (2, 1)), step=step)
        assert mask.mean() == 0.5
        assert not mask[:, : mask.shape[1] // 2].any()
        assert projected(v, f, plane=5.0, step=step).sum() == 0
        assert projected(v, f, plane=-2.0, step=step).all()
        # A hole between two separated slabs must not be filled in.
        strip = v.copy()
        strip[:, 0] = 2
        strip[2:, 1] = -0.3
        other = strip * np.array([1, -1, 1])
        mask = projected(np.vstack([strip, other]), np.vstack([f, f + len(strip)]), step=step)
        assert mask.mean() == pytest.approx(2.1 / 2.7)


def test_wider_axial_bearing_changes_only_one_limit():
    s = Trial()
    standard, wide = (
        assemble(a.profile, physical=True, left_shield_kg=a.shield_kg, right_hand=a.hand).plant
        for a in (replace(s, extended=False), s)
    )
    assert standard.gross == wide.gross == 64500
    assert standard.parts == wide.parts
    assert standard.joints[2].name == "shoulder_twist_l"
    assert standard.joints[2].limits == [-53, 53]
    assert wide.joints[2].limits == [-100, 53]
    assert tuple(
        replace(j, limits=[-100, 53]) if i == 2 else j for i, j in enumerate(standard.joints)
    ) == tuple(wide.joints)


@pytest.mark.parametrize("action", ("throw", "standard", "open", "keep"))
def test_playback_uses_forearm_until_release(action):
    src = OUT / ("standard/rifle" if action == "standard" else "rifle/" + action)
    if not (src / "flight.npz").is_file():
        pytest.skip("Run the study with archived trajectories to replay it")
    spec = Trial(**read(src / "input.json"))
    p = assemble(spec.profile, physical=True, left_shield_kg=spec.shield_kg, right_hand=spec.hand).plant
    frames = armed_samples(spec.item, action)
    t, free = np.asarray(frames["t"]), np.array(frames["free"])
    assert np.all(np.diff(t) > 0) and {7.598, 7.6, 7.602} <= set(t)
    np.testing.assert_array_equal(free, (t >= 7.6) & spec.released)
    x, R = fk(p.joints, np.asarray(frames["q"])[~free])["fore_l"]
    plate = np.asarray(frames["plate"])[~free]
    np.testing.assert_allclose(plate[:, :3], x + R @ p.plate["center_m"], atol=2e-7)
    np.testing.assert_allclose(Rotation.from_quat(plate[:, 3:]).as_matrix(), R, atol=2e-7)
    if action == "throw":
        assert np.count_nonzero(t == 12.16) == 1 and t[-1] > 12.16
        np.testing.assert_allclose(np.array(frames["shieldY"])[free], 4.1, atol=1e-6)
