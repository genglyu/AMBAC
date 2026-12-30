"""Interrupt WebGL in both offline modes and verify the live logs survive."""

import argparse
from pathlib import Path

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera
from viewer.orbit.check_browser import capture, press, snapshot, start


def interrupt(page):
    page.evaluate("""() => {
      window.contextTest = document.querySelector('#scene').getContext('webgl2')
        .getExtension('WEBGL_lose_context')
      contextTest.loseContext()
    }""")
    page.wait_for_selector("body.recovering #loader")
    assert "恢复" in page.inner_text("#loadText")
    page.wait_for_function("!document.pointerLockElement")
    page.wait_for_timeout(250)
    page.evaluate("window.contextTest.restoreContext()")
    page.wait_for_selector("#loader", state="hidden", timeout=60000)
    page.wait_for_function("""() => !document.querySelector('#scene')
                            .getContext('webgl2').isContextLost()""")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("dest", type=Path)
    p.add_argument("--software", action="store_true")
    a = p.parse_args()
    a.dest.mkdir(exist_ok=True, parents=True)
    errors = []
    with sync_playwright() as pw:
        browser = camera(pw, desktop=a.software)
        try:
            page = browser.new_page(viewport=dict(width=1280, height=760), accept_downloads=True)
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.goto(a.source.resolve().as_uri())
            start(page, a.software)
            page.keyboard.down("w")
            page.wait_for_function("Number(document.querySelector('#speed').textContent)>1")
            page.keyboard.up("w")
            press(page, "f")
            press(page, "c")
            page.wait_for_selector("#pin.lit", state="attached")
            interrupt(page)
            assert page.inner_text("#startName") == "继续飞行"
            snapshot(page, a.dest / "restore.png")
            page.click("#compare")
            paused = capture(page, a.dest, "paused")
            page.click("#close")
            page.click("#bench")
            page.click("#probe")
            page.wait_for_selector("#benchPause")
            page.wait_for_timeout(350)
            interrupt(page)
            assert page.inner_text("#benchPause") == "继续"
            progress = page.locator("#benchProgress").get_attribute("style")
            snapshot(page, a.dest / "suspended.png")
            assert progress == page.locator("#benchProgress").get_attribute("style")
            page.click("#benchSpeed")
            page.click("#benchPause")
            page.wait_for_selector("#saveBench:enabled", timeout=150000)
            capture(page, a.dest, "after-probe", button="#saveBench", trial=True)
            page.click("#leaveBench")
            page.click("#compare")
            still = capture(page, a.dest, "still")
            for k in ["ticks", "events", "finish", "trace_20Hz"]:
                assert paused[k] == still[k], k
            page.click("#close")
            page.keyboard.down("a")
            page.wait_for_function("!!document.pointerLockElement")
            page.wait_for_timeout(500)
            page.keyboard.up("a")
            press(page, "Escape")
            page.click("#compare")
            resumed = capture(page, a.dest, "resumed")
            assert resumed["ticks"] > paused["ticks"] > 0
            assert resumed["trace_20Hz"][: len(paused["trace_20Hz"])] == paused["trace_20Hz"]
            assert not errors, errors
            print(
                "Recovered flight, observation, both exports and resumption passed.",
                paused["ticks"],
                resumed["ticks"],
            )
        finally:
            browser.close()


if __name__ == "__main__":
    main()
