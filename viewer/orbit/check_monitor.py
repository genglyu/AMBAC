"""Check the reciprocal limb survey in a browser using only the public UI."""

import argparse
import re
from pathlib import Path

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera

from .check_browser import capture, snapshot, start


def verify(page, dest, trials, path, mobile):
    errors = []
    page.on("pageerror", lambda err: errors.append(str(err)))
    page.on(
        "request", lambda req: errors.append(req.url[:64]) if re.match("^https?://", req.url) else None
    )
    page.on("console", lambda msg: errors.append(msg.text) if msg.type == "error" else None)
    page.goto(path.resolve().as_uri())
    start(page, False)
    name = "phone" if mobile else "wide"
    snapshot(page, dest / (name + "-home.png"))
    for number, (vehicle, kind) in enumerate(trials):
        if page.input_value("#vehicle") != vehicle:
            page.select_option("#vehicle", vehicle)
            page.wait_for_function(
                "v => !document.body.classList.contains('loading') && document.querySelector('#roster').value === v",
                arg=vehicle,
                timeout=50000,
            )
        page.click("#bench")
        page.wait_for_selector("#monitor", state="visible")
        page.select_option("#change", kind)
        page.fill("#randomSeed", "471")
        if number == 0:
            page.click("#benchSpeed")
            snapshot(page, dest / (name + "-setup.png"))
        page.click("#probe")
        if number == 0:
            page.click("#benchPause")
            page.wait_for_function("document.querySelector('#benchPause').textContent==='继续'")
            frozen = page.inner_text("#elapsed")
            snapshot(page, dest / (name + "-probe.png"))
            assert page.inner_text("#elapsed") == frozen
            page.click("#benchPause")
        if kind != "twin":
            page.wait_for_selector("#paths button", timeout=60000)
            if number == 0:
                page.wait_for_timeout(750)
                snapshot(page, dest / (name + "-test.png"))
            locked = page.locator('#paths button[data-method="conventional"]')
            if locked.is_disabled():
                assert "未执行" in locked.inner_text()
            else:
                locked.click()
        page.wait_for_selector("#saveBench:enabled", timeout=75000)
        page.evaluate("document.querySelector('#benchSheet').scrollTop=0")
        snapshot(page, dest / (name + "-" + vehicle + "-" + kind + ".png"))
        if kind != "twin" and page.locator('#paths button[data-method="active"]').is_enabled():
            page.click('#paths button[data-method="active"]')
            page.wait_for_selector('#paths button[data-method="active"][aria-pressed="true"]')
        log = capture(page, dest, name + "-" + vehicle + "-" + kind, button="#saveBench", trial=True)
        assert log["request"]["kind"] == kind and log["vehicle"] == vehicle
        if kind != "twin":
            executing = any(r["selected"] is not None for r in log["branches"].values())
            assert log["ticks"] == (2160 if executing else 0)
            assert log["estimate"]["choice"]["kind"] == kind
            if not executing:
                assert log["selection"] is None and not log["trace_20Hz"]
            for key, r in log["branches"].items():
                button = page.locator(f'#paths button[data-method="{key}"]')
                assert button.is_disabled() == (r["selected"] is None)
                options = [
                    o
                    for o in r["proposals"]
                    if o["within"] and o["settled_s"] <= log["request"]["deadline"]
                ]
                if not options:
                    assert r["selected"] is None and r["measured"] is None
                else:
                    assert r["selected"] == min(options, key=lambda x: x["cost"]["score"])
                    for opt in options:
                        assert opt["limit_violations"] == 0 and opt["settled_s"] > 0
                        assert all(d["within_limits"] for d in opt["deviation"])
                        assert (
                            abs(opt["cost"]["score"] - sum(opt["cost"]["components"].values())) < 1e-10
                        )
                    m = r["measured"]
                    assert m["on_time"] == (m["within"] and m["settled_s"] <= log["request"]["deadline"])
                    assert m["settled_s"] is None or m["settled_s"] > 0
                    assert len(m["valve_Ns"]) == len(log["valve_names"])
            # A nominal route competes only at its new-model price.
            eligible = {
                k: r["selected"] for k, r in log["branches"].items() if k != "nominal" and r["selected"]
            }
            checked = log["review"]["check"]
            if checked and checked["within"] and checked["settled_s"] <= log["request"]["deadline"]:
                eligible["nominal"] = checked
            expected = min(eligible, key=lambda k: eligible[k]["cost"]["score"], default=None)
            assert expected == log["selection"]
        else:
            assert not log["branches"] and log["estimate"]["choice"] is None and log["ticks"] == 0
        page.click("#reconfigure")
        if mobile:
            page.tap("#leaveBench")
        else:
            page.keyboard.press("Escape")
        page.wait_for_selector("#play")
        assert not errors, errors
        print(name, vehicle, kind, log["selection"], flush=True)
    page.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("html", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    a.out.mkdir(exist_ok=True, parents=True)
    with sync_playwright() as pw:
        browser = camera(pw)
        try:
            for mobile, trials in [
                (
                    False,
                    [
                        ("ball", "left"),
                        ("zeong", "right"),
                        ("oggo", "left"),
                        ("rx78", "supplyR"),
                        ("zaku", "light"),
                        ("zaku", "twin"),
                    ],
                ),
                (True, [("ball", "supplyL")]),
            ]:
                viewport = dict(width=390, height=844) if mobile else dict(width=1440, height=900)
                page = browser.new_page(
                    viewport=viewport, has_touch=mobile, is_mobile=mobile, accept_downloads=True
                )
                verify(page, a.out, trials, a.html, mobile)
        finally:
            browser.close()


if __name__ == "__main__":
    main()
