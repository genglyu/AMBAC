"""Exercise an offline release in Chrome through the public controls and exported log."""

import argparse
import json
import re
from pathlib import Path

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera


def start(page, software):
    page.wait_for_selector("body[data-ready]", state="attached", timeout=50000)
    if software:
        page.click("#settings")
        page.uncheck("#detail")
        page.click("#close")


def snapshot(page, path):
    page.wait_for_timeout(400)
    assert not page.locator("#loader").is_visible()
    page.screenshot(path=path)


def press(page, key):
    page.keyboard.press(key)


def capture(page, dest, label, *, button="#save", trial=False):
    with page.expect_download(timeout=10000) as info:
        page.click(button)
    name = dest / (label + ".json")
    info.value.save_as(name)
    data = json.loads(name.read_text())
    if trial:
        assert data["version"] == "ambac.orbit.survey.1" and data["probe_ticks"] == 576
    else:
        assert data["ticks"] > 0 and not data["truncated"]
    return data


def verify(page, dest, mobile=False):
    if mobile:
        snapshot(page, dest / "initial-touch.png")
        page.tap("#demo")
        page.wait_for_selector("#takeoff", state="visible")
        page.tap("[data-step='right']")
        page.wait_for_selector("#takeoff", state="hidden")
        page.wait_for_selector("#mobile", state="visible")
        page.tap("[data-step='hold']")
        page.wait_for_selector("#lock.lit", state="attached")
        page.tap("[data-step='park']")
        page.wait_for_selector("#pin.lit", state="attached")
        on_screen = page.evaluate(
            "Array.from(document.querySelectorAll('#mobile button')).every(e=>{const r=e.getBoundingClientRect();return r.left>=0&&r.right<=innerWidth&&r.bottom<=innerHeight})"
        )
        assert on_screen
        snapshot(page, dest / "touch.png")
        return
    snapshot(page, dest / "launch.png")
    assert page.evaluate("typeof flightTest==='undefined'")
    page.click("#binding")
    page.click('[data-action="forward"]')
    press(page, "i")
    assert page.inner_text('[data-action="forward"] kbd') == "I"
    page.click('[data-action="look"]')
    page.mouse.click(89, 146, button="middle")
    assert page.inner_text('[data-action="look"] kbd') == "中键"
    page.click('[data-action="hold"]')
    press(page, "c")
    assert page.inner_text('[data-action="park"] kbd') == "F"
    page.reload()
    start(page, False)
    assert page.inner_text('[data-key="forward"]') == "I"
    page.keyboard.down("i")
    page.wait_for_function("!!document.pointerLockElement")
    page.wait_for_function("Number(document.querySelector('#speed').textContent)>1")
    page.keyboard.up("i")
    press(page, "Escape")
    page.wait_for_function("!document.pointerLockElement")
    page.click("#binding")
    assert page.inner_text('[data-action="look"] kbd') == "中键"
    page.click("#restore")
    assert page.inner_text('[data-action="forward"] kbd') == "W"
    page.click("#close")
    page.click("#settings")
    page.select_option("#scale", "3")
    page.click("#home")
    # A stale pre-reset speed can meet the next threshold before any new tick.
    page.wait_for_function(
        "!!document.pointerLockElement && Number(document.querySelector('#speed').textContent)===0"
    )
    page.keyboard.down("w")
    page.keyboard.down("Shift")
    page.wait_for_function("Number(document.querySelector('#speed').textContent)>4")
    page.keyboard.up("Shift")
    page.keyboard.up("w")
    page.mouse.move(620, 265)
    page.wait_for_function("Number(document.querySelector('#error').textContent)>1")
    page.mouse.down(button="right")
    page.mouse.move(822, 92)
    page.wait_for_selector("#watch.lit", state="attached")
    snapshot(page, dest / "look.png")
    page.mouse.up(button="right")
    press(page, "f")
    press(page, "c")
    page.wait_for_selector("#pin.lit", state="attached")
    page.wait_for_selector("#lock.lit", state="attached")
    page.mouse.move(460, 160)
    page.wait_for_function(
        "Number(document.querySelector('#speed').textContent)<0.05 && Number(document.querySelector('#error').textContent)<.15"
    )
    snapshot(page, dest / "hold.png")
    press(page, "v")
    assert "常规" in page.locator("#pilotName").inner_text() or page.wait_for_selector("#switch.other")
    press(page, "Escape")
    page.wait_for_function("!document.pointerLockElement")
    page.click("#compare")
    log = capture(page, dest, "manual")
    assert log["finish"][0]["translation_Ns"] > 0
    assert log["finish"][0]["attitude_Ns"] > 0
    assert log["finish"][1]["q_rad"] == log["trace_20Hz"][0][5]["q_rad"]
    assert log["finish"][0]["q_rad"] != log["trace_20Hz"][0][4]["q_rad"]
    assert log["trace_20Hz"][-1][3] is not None
    assert {"look", "forward", "boost", "park", "hold"} <= {
        e[2] for e in log["events"] if e[1] == "down"
    }
    assert any(e[1] == "view" for e in log["events"])
    page.click("#repeatTest")
    page.wait_for_selector("#console[open]", state="visible", timeout=80000)
    trial = capture(page, dest, "drill")
    assert trial["completion_s"] and min(trial["completion_s"]) > 0 and trial["ticks"] == 2160
    assert all(r["translation_Ns"] == 0 and r["error_deg"] < 0.5 for r in trial["finish"])
    snapshot(page, dest / "comparison.png")
    page.click("#close")
    for k in ["ball", "oggo", "zaku", "zeong", "rx78"]:
        page.select_option("#vehicle", k)
        page.wait_for_function(
            "k=>!document.body.classList.contains('loading')&&document.querySelector('#roster').value===k",
            arg=k,
        )
        snapshot(page, dest / (k + ".png"))
    page.click("#demo")
    page.wait_for_selector("#takeoff", state="visible")
    page.wait_for_selector("#pin.lit", state="attached", timeout=60000)
    snapshot(page, dest / "demonstration.png")
    page.wait_for_function(
        "document.querySelector('#startName').textContent==='接手飞行'", timeout=80000
    )
    page.click("#compare")
    demo = capture(page, dest, "demo")
    assert demo["ticks"] == demo["demo_ticks"] == 2564
    assert demo["gates"][0][0]["pass"]
    assert demo["completion_s"] is None
    page.click("#close")
    page.click("#demo")
    page.wait_for_function("Number(document.querySelector('#speed').textContent)>3")
    page.click("#takeoff")
    page.wait_for_function("!!document.pointerLockElement")
    page.keyboard.down("a")
    page.wait_for_timeout(350)
    page.keyboard.up("a")
    press(page, "Escape")
    page.wait_for_function("!document.pointerLockElement")
    page.click("#compare")
    handoff = capture(page, dest, "handoff")
    assert 0 < handoff["demo_ticks"] < handoff["ticks"]
    assert any(e[1:] == ["down", "left"] for e in handoff["events"])
    assert not handoff["gates"][0]
    print(
        "Pose, holds, pointer lock, view, remap, export, drill, five models, demo and takeover passed.",
        flush=True,
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("input", type=Path)
    p.add_argument("folder", type=Path)
    p.add_argument("--software", action="store_true")
    a = p.parse_args()
    a.folder.mkdir(exist_ok=True, parents=True)
    with sync_playwright() as pw:
        browser = camera(pw, desktop=a.software)
        try:
            for mobile in (False, True):
                vp = dict(width=390, height=844) if mobile else dict(width=1400, height=880)
                page = browser.new_page(
                    viewport=vp, has_touch=mobile, is_mobile=mobile, accept_downloads=True
                )
                errors = []
                page.on("pageerror", lambda err, errors=errors: errors.append(str(err)))
                page.on(
                    "console",
                    lambda line, errors=errors: (
                        errors.append(line.text) if line.type == "error" else None
                    ),
                )
                page.on(
                    "request",
                    lambda req, errors=errors: (
                        errors.append(req.url[:80]) if re.match("^https?://", req.url) else None
                    ),
                )
                page.goto(a.input.resolve().as_uri())
                start(page, a.software)
                verify(page, a.folder, mobile)
                assert not errors, errors
                page.close()
        finally:
            browser.close()
    print("Responsive touch layout passed. No browser errors or web requests.")


if __name__ == "__main__":
    main()
