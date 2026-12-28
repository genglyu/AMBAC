"""Smoke-test the optional loopback planner with real numerical solves and a temporary archive."""

import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from ambac.twin.lab import OUT, create  # noqa: E402


def check(browser, server):
    page = browser.new_page(viewport={"width": 1280, "height": 720})
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)[:200]))
    page.set_default_timeout(60000)
    for path, flag in (
        ("mobility", "!!window.atlas"),
        ("equipment", "!!window.payloadLab"),
        ("operations", "!!window.opLab"),
        ("report", "document.querySelectorAll('article').length >= 24"),
    ):
        page.goto(f"http://127.0.0.1:{server.server_port}/{path}.html")
        page.wait_for_function(flag)
    page.goto(f"http://127.0.0.1:{server.server_port}/")
    page.wait_for_function("window.ready===true")
    page.click("#newTrial")
    page.select_option("#kind", "arrival")
    page.select_option("#craft", "zaku")
    page.select_option("#preset", "saving")
    page.select_option("#posture", "moving")
    command = page.locator("#trialCommand").text_content()
    assert command == (
        "python -m ambac.twin --vehicle zaku --length 60 --turns 1 --moving --gimbal 15 10 30 45 "
        "--weights 1 0.85 0.65 --relax-time --turn-vector 3 -11 19 --html"
    )
    rect = page.locator("#runTrial").bounding_box()
    assert 0 < rect["y"] < 721 - rect["height"]
    page.click("#runTrial")
    page.wait_for_function("window.current.startsWith('trial_') && lab.time > 0")
    page.evaluate("lab.play(false)")
    m = page.evaluate("lab.stats")
    ident = m["id"]
    assert m["passed"] and m["key"] == "zaku" and m["relative_rotvec"] == [3, -11, 19]
    assert m["turn"]["open_deg"] > 22 and abs(m["distance_m"] - 60) < 0.01
    assert m["style"] != "rigid" and m["weights"]["work"] == 0.65
    root = server.archive / ident
    assert (root / "custom.npz").stat().st_size > 1000
    assert json.loads((root / "parameters.json").read_text()) == m["trial"]
    assert json.loads((root / "custom.json").read_text())["loss"] == m["loss"]
    page.reload()
    page.wait_for_function("window.ready===true")
    assert page.evaluate("lab.stats") == m
    page.click("#help")
    assert ident in page.locator("#details").text_content()
    page.keyboard.press("Escape")
    page.click("#newTrial")
    assert page.locator("#trialCommand").text_content() == command
    page.set_viewport_size({"width": 390, "height": 844})
    page.select_option("#kind", "pure")
    page.select_option("#craft", "rx78")
    assert (
        page.locator("#trialCommand")
        .text_content()
        .endswith("--pure --goal 17 -21 33 --optimize-turn --weights 1 0 0.65 --html")
    )
    assert page.locator("#costSet").is_visible()
    assert not page.locator("#fuelWeight").is_visible()
    page.uncheck("#optTurn")
    assert page.locator("#trialCommand").text_content().endswith("--pure --goal 17 -21 33 --html")
    assert not page.locator("#routeSet").is_visible()
    assert not page.locator("#costSet").is_visible()
    page.check("#optTurn")
    page.click("#runTrial")
    page.wait_for_function("k => current !== k && lab.stats.experiment === 'custom'", arg=ident)
    assert page.evaluate("lab.stats.passed && lab.stats.fuel_kg===0 && lab.stats.key==='rx78'")
    assert page.evaluate("lab.stats.turn.search.selected==='single' && lab.stats.work_kJ < 75")
    page.click("#newTrial")
    page.select_option("#preset", "fast")
    page.click("#followUp > summary")
    page.select_option("#extraTurns", "3")
    assert page.locator("#trialCommand").text_content().count("--next-goal") == 3
    page.click("#runTrial")
    page.wait_for_function("lab.stats.coasts?.length===4")
    assert page.evaluate("lab.stats.passed && lab.stats.fuel_kg===0 && lab.stats.total_s < 13")
    page.evaluate("lab.play(false);lab.seek(4.4);lab.render()")
    assert page.locator("#phase").text_content() == "断控漂浮"
    page.click("#help")
    assert "28 / -12 / 28" in page.locator("#details").text_content()
    page.keyboard.press("Escape")
    page.click("#survey")
    assert page.locator("#subset").input_value() == "custom"
    assert page.locator("#table tbody tr").count() == 3
    page.click(f'[data-open="{ident}"]')
    page.wait_for_function("k => current === k", arg=ident)
    page.goto((OUT / "index.html").as_uri())
    page.wait_for_function("window.ready===true")
    page.click("#newTrial")
    assert not page.locator("#runTrial").is_visible()
    assert page.locator("#commandBox").evaluate("(x)=>x.open")
    assert "npm ci" in page.locator("#offlineInfo").text_content()
    assert not errors, errors
    print(
        "Passed live arrival, zero-jet turn, saved results, comparison, restored controls, offline command"
    )


if __name__ == "__main__":
    with TemporaryDirectory() as archive, create(0, Path(archive)) as server:
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with sync_playwright() as pw:
                browser = pw.chromium.launch(
                    channel="chrome", args=["--no-sandbox", "--enable-unsafe-swiftshader"]
                )
                check(browser, server)
                browser.close()
        finally:
            server.shutdown()
            thread.join()
