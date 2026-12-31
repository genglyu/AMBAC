"""Small fixtures built for the checked installation, never training results."""

import json
from dataclasses import replace

import numpy as np
import pytest


def require_program(name):
    """Only archival course replays require the original knots and pressures."""
    from ambac.twin.ms_course import OUT

    if not (OUT / (name + "-plan.json")).is_file():
        pytest.skip(f"Ground replay needs the original {name} program")


@pytest.fixture(scope="session")
def shape_files(tmp_path_factory):
    """One physical ball trial. Other keys are inert placeholders for reader tests."""
    from ambac.twin.authority import DIRECTIONS
    from ambac.twin.control.adaptive.body import calibrated
    from ambac.twin.control.gate import digest
    from ambac.twin.control.spline import SETTINGS, candidate
    from ambac.twin.fleet import catalogue_digest
    from ambac.twin.ms_ambac import initial
    from ambac.twin.ms_comparison import TARGET

    folder = tmp_path_factory.mktemp("shapes")
    shapes, strokes = folder / "shapes.json", folder / "strokes.json"
    context = digest(dict(fixture="one ball manoeuvre", catalogue=catalogue_digest()))
    items = {}
    for key in SETTINGS:
        offsets = np.zeros((2, len(calibrated(key).names))).tolist()
        for i in range(len(DIRECTIONS)):
            items[f"{key}-{i:02d}"] = dict(
                index=len(items), offsets_rad=offsets, clock_coefficients=[1] * 6
            )
    req, _, ch, inv = initial("ball")
    detail = candidate(replace(req, target=TARGET), ch, inv).detail
    for field in ("offsets_rad", "clock_coefficients"):
        items["ball-08"][field] = detail[field]
    shapes.write_text(
        json.dumps(dict(catalogue_sha256=catalogue_digest(), sources=[context], trajectories=items))
    )
    joints = list(calibrated("ball", ("left_arm",)).names)
    rows = [
        dict(
            vehicle="ball",
            missing="left_arm",
            direction=i,
            joints=joints,
            layout=[2, 2, 1],
            offsets_rad=np.zeros((4, len(joints))).tolist(),
            clock_coefficients=[1] * 6,
        )
        for i in range(len(DIRECTIONS))
    ]
    strokes.write_text(
        json.dumps(dict(catalogue_sha256=catalogue_digest(), context=context, strokes=rows))
    )
    return shapes, strokes


@pytest.fixture(scope="session")
def adviser_files(tmp_path_factory):
    """Exercise proposal exports and replay without importing a legacy trained policy."""
    from ambac.twin.control.adaptive.adviser import WIDTHS, interface
    from ambac.twin.control.adaptive.features import NAMES
    from ambac.twin.control.gate import digest, series_digest

    folder = tmp_path_factory.mktemp("adviser")
    rng = np.random.default_rng(547)
    for mode, widths in WIDTHS.items():
        width = len(NAMES)
        fields = dict(
            mode=np.array(mode),
            interface=np.array(interface()),
            training=np.array(digest(dict(fixture="untrained", seed=547))),
            mean=np.zeros(width),
            scale=np.ones(width),
        )
        for i, size in enumerate(widths):
            fields[f"w{i}"] = rng.normal(0, 0.003, (width, size))
            fields[f"b{i}"] = np.zeros(size)
            width = size
        # Use an interior blend or one of the legal fixed proposals.
        bias = fields[f"b{len(widths) - 1}"]
        if mode == "generate":
            bias[-1] = -1
        else:
            bias[1] = 2
        np.savez(folder / f"{mode}.npz", fingerprint=series_digest(fields), **fields)
    return folder
