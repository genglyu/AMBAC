"""Open the exported kit without a server. Repeat real trials from dashboard links."""

import argparse
import csv
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera

from .check_browser import capture, press, start
from .check_strategy import finished
from .comparison import read
from .qualify import HERE, PREFERENCES, sha


def open_kit(path, dest):
    with ZipFile(path) as z:
        manifest = z.read("SHA256SUMS").decode().splitlines()
        assert len(manifest) + 1 == len(z.namelist())
        for line in manifest:
            digest, name = line.split("  ", 1)
            assert Path(name).parent in (Path("."), Path("CSV")) and Path(name).name
            filename = Path(z.extract(name, dest))
            assert sha(filename) == digest
    report = read(dest / "flight.json")
    assert sha(dest / "orbit.html") == report["build"]["release_sha256"]
    with (dest / "CSV/AMBAC-paired.csv").open(encoding="utf-8-sig", newline="") as stream:
        pairs = list(csv.DictReader(stream))
    summary = report["overview"]
    assert (
        len(pairs)
        == summary["requests"]
        == len({(r["group"], r["vehicle"], r["axis_id"]) for r in pairs})
    )
    for mode in ("normal", "fast"):
        prefix = f"mixed_{mode}_"
        baseline = f"fixed_{mode}_"
        overlap = [r for r in pairs if r[prefix + "settled_s"] and float(r[prefix + "overlap_s"]) > 0]
        paired = [r for r in overlap if r[baseline + "settled_s"]]
        rows = summary["actual_joint"][mode]["fixed"]
        assert len(overlap) == rows["observed"] and len(paired) == rows["joint_in_pair"]
        assert (
            sum(
                float(r[prefix + "propellant_kg"]) < float(r[baseline + "propellant_kg"]) - 1e-8
                for r in paired
            )
            == rows["metrics_for_paired_simultaneous_motion"]["propellant_kg"]["joint_lower"]
        )
    with (dest / "CSV/AMBAC-interpolation.csv").open(encoding="utf-8-sig", newline="") as stream:
        tests = list(csv.DictReader(stream))
    assert len(tests) == report["forecast"]["attempts"]
    print("paired", len(pairs), "interpolation", len(tests), flush=True)


def fly(board, dest, source, out, vehicle, group, i, profile="", fast=False):
    address = (dest / "orbit-comparison.html").as_uri() + f"#vehicle={vehicle}&axis={i}&group={group}"
    board.goto(address + ("&view=weights" if profile else ""))
    board.wait_for_function("key=>document.querySelector('#craft').value===key", arg=vehicle)
    if profile:
        board.click("#" + profile)
    assert board.input_value("#axis") == str(i)
    bias = PREFERENCES[profile] if profile else [50, 20, 15, 15]
    policy = "mixed-fast" if fast else profile or "mixed-normal"
    directory = "weights" if profile and not fast else group
    expected = read(source / directory / f"{vehicle}-{policy}.json")
    trial = expected["trials"][i]
    with board.context.expect_page() as page:
        board.click("#simulate")
    run = page.value
    try:
        start(run, False)
        assert run.url.split("#")[0] == (dest / "orbit.html").as_uri()
        assert run.input_value("#vehicle") == vehicle
        run.click("#settings")
        run.select_option("#scale", "3")
        run.click("#close")
        press(run, "Shift+y" if fast else "y")
        finished(run)
        key = f"{group}-{vehicle}-{i}-{policy}-{profile or 'default'}"
        actual = capture(run, out, key)
    finally:
        run.close()
    assert actual["turn_axis"] == trial["axis"] and actual["initial_bias"] == bias
    assert actual["trial_boost"] is fast and actual["ticks"] == expected["ticks"]
    # A standard 30° cube-axis trial has its own compact event format.
    if actual["mode"] == "30deg":
        assert group == "grid" and expected["degrees"] == 30 and expected["ticks"] == 2160
        assert "turn_angle_deg" not in actual and "turn_window_s" not in actual
    else:
        assert actual["mode"] == "turn" and actual["turn_angle_deg"] == expected["degrees"]
        assert actual["turn_window_s"] * 120 == expected["ticks"]
    observed = actual["comparison"][0]
    assert observed["mode"] == "mixed" and observed["fast"] is fast
    for k in (
        "angular_entry_s",
        "settled_s",
        "off_axis_deg",
        "concurrent_s",
        "positive_J",
        "equivalent_kg",
        "peak_m",
        "dv_m_s",
        "overloads",
    ):
        assert observed[k] == trial[k], (key, k, observed[k], trial[k])
    print(key, observed["settled_s"], "s", round(observed["equivalent_kg"], 4), "kg", flush=True)
    return out / (key + ".json")


def verify(source, out):
    out.mkdir(parents=True)
    tapes = []
    errors = []
    with TemporaryDirectory(dir=out, prefix="离线试飞 ") as temp, sync_playwright() as pw:
        dest = Path(temp).resolve()
        open_kit(source / "AMBAC-flight.zip", dest)
        browser = camera(pw)
        try:
            context = browser.new_context(
                offline=True, accept_downloads=True, viewport=dict(width=1360, height=880)
            )
            context.on("weberror", lambda error: errors.append(str(error.error)))
            context.on("request", lambda r: errors.append(r.url) if r.url.startswith("http") else None)
            board = context.new_page()
            for key in ("thrift", "equal", "rapid"):
                tapes.append(fly(board, dest, source, out, "zeong", "grid", 18, key))
            tapes.append(fly(board, dest, source, out, "zeong", "grid", 18, "thrift", True))
            tapes.append(fly(board, dest, source, out, "zeong", "novel", 19, fast=True))
            tapes.append(fly(board, dest, source, out, "zaku", "long", 21))
            assert not errors, errors
        finally:
            browser.close()
    subprocess.run(["node", HERE / "verify_log.mjs", source / "installed.json", *tapes], check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    verify(args.source, args.out)
