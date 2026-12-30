"""Request a registered probe over file: from the research page and inspect it in Chrome."""

import argparse
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np
from playwright.sync_api import sync_playwright

from ambac.twin.design_data import ORDER
from scripts.documentary.render import camera
from viewer.orbit.check_browser import capture, snapshot, start


def seed(key, axis):
    blob = json.dumps([20311112, key, axis], separators=(",", ":")).encode()
    return int.from_bytes(hashlib.sha256(blob).digest()[:4], "big")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("dest", type=Path)
    p.add_argument("--sensors", type=Path)
    a = p.parse_args()
    a.dest.mkdir(exist_ok=True, parents=True)
    errors = []
    with sync_playwright() as pw:
        web = camera(pw)
        page = web.new_page(viewport=dict(width=1430, height=810), accept_downloads=True)
        try:
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.goto(a.source.resolve().as_uri() + "#probe=ball-08")
            start(page, False)
            page.wait_for_selector("#paired")
            assert page.input_value("#vehicle") == "ball" and page.input_value("#change") == "light"
            axes = [list(d) for d in itertools.product((-1, 0, 1), repeat=3) if any(d)]
            assert page.input_value("#direction") == "-1,1,1"
            assert int(page.input_value("#randomSeed")) == seed("ball", 8)
            assert page.input_value("#angle") == "30" and page.input_value("#allowance") == "18"
            assert "已载入" in page.inner_text("#pairedContext")
            assert page.evaluate("JSON.parse(document.querySelector('#pairedSeeds').textContent)") == {
                k: [seed(k, j) for j in range(26)] for k in ORDER
            }
            directions = page.locator("#direction option").all_text_contents()
            assert len(directions) == 27
            directions = page.locator("#direction option").evaluate_all(
                "items=>items.slice(1).map(v=>v.value.split(',').map(Number))"
            )
            assert directions == axes
            snapshot(page, a.dest / "paper.png")
            page.select_option("#direction", "novel")
            assert page.locator("#paired").is_disabled()
            page.select_option("#direction", "-1,1,1")
            page.fill("#randomSeed", "42")
            assert "已载入" not in page.inner_text("#pairedContext")
            page.click("#paired")
            page.click("#benchSpeed")
            page.click("#probe")
            page.wait_for_selector("#saveBench:enabled", timeout=120000)
            data = capture(page, a.dest, "paired", button="#saveBench", trial=True)
            assert data["vehicle"] == "ball" and data["request"] == dict(
                kind="light", seed=seed("ball", 8), axis=[-1, 1, 1], angle=30, deadline=18
            )
            if a.sensors:
                packet = json.loads((a.sensors / "ball-8.json").read_bytes())
                for obs, ref in zip(data["sensors"], packet["sensors"], strict=True):
                    for channel in ("accel_m_s2", "optical_xyzw"):
                        assert np.allclose(obs[channel], ref[channel], atol=1e-12, rtol=0)
                assert (
                    abs(packet["estimate"]["choice"]["mass"] - data["estimate"]["choice"]["mass"]) < 1e-7
                )
            page.click("#leaveBench")
            page.wait_for_selector("#play")
            assert not errors, errors
            print(
                "Five complete seed books, 26 axes, link, editing, trial and independent observations passed."
            )
        finally:
            web.close()


if __name__ == "__main__":
    main()
