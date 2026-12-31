"""Re-measure the installed nozzle mouths on a running test build in Chrome."""

import argparse
import json
from pathlib import Path

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera
from viewer.orbit.check_browser import start


def run(page, key):
    script = Path(__file__).with_suffix(".js").read_text()
    rows = page.evaluate(f"({script})", key)
    # The skirt circles fitted to the original polygonal lips have a small
    # geometric residual. All other sampled markers are within 10 micrometres.
    for row in rows:
        assert row["mount"] < 1e-5, (key, row["phase"], row["mount"], row["shoulder"])
        assert row["plume"] < 1e-10
        assert row["grip"] < 1e-5
        for name, error in row["residual"].items():
            skirt = key == "zeong" and name.startswith(("aft_", "front_"))
            assert error < (0.0008 if skirt else 1e-5), (key, row["phase"], name, error)
    if key in {"rx78", "zaku"}:
        peak = next(r for r in rows if r["phase"] == "peak")
        assert any(
            1 < load <= 3 + 1e-9 and min(map(abs, axes)) > 0.001
            for load, axes in zip(peak["bell_load"], peak["axes"], strict=True)
        )
        for side in range(2):
            assert rows[0]["axes"][side] == [0, 0]
            for axis in range(2):
                assert any(abs(r["axes"][side][axis]) > 0.001 and r["bell_N"][side] > 1 for r in rows), (
                    key,
                    side,
                    axis,
                )
        assert rows[-1]["phase"] == ("release" if key == "rx78" else "return")
    if key == "zaku":
        for row in rows:
            a = row["shoulder"]
            if row["grab"]:
                assert row["grab"]["error"] < 1e-6
            if row["phase"] == "weapon" or "-" in row["phase"]:
                assert a is None
                continue
            assert a["muzzle"][0] > 8 and a["rear"][0] < -6
            assert a["magazine"][0] < -3 and a["magazine"][2] > 4
        assert {r["grab"]["name"] if r["grab"] else None for r in rows} == {"launcher", "axe", None}
    total = sum(r["n"] for r in rows)
    active = sum(r["on"] for r in rows)
    assert total and active
    print(key, len(rows), total, active, "peak (mm)", max(r["peak"] for r in rows) * 1000)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with sync_playwright() as pw:
        web = camera(pw)
        try:
            page = web.new_page(viewport={"width": 1340, "height": 822})
            errors = []
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.goto(args.input.resolve().as_uri())
            start(page, False)
            assert page.evaluate("typeof flightTest==='object'"), "Build with --test"
            data = {key: run(page, key) for key in ["rx78", "zaku", "ball", "zeong", "oggo"]}
            assert not errors, errors
            args.output.write_text(json.dumps(data, indent=2) + "\n")
        finally:
            web.close()


if __name__ == "__main__":
    main()
