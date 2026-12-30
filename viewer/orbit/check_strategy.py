"""Drive the release UI, then inspect its own records of the flight."""

import argparse
from pathlib import Path

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera

from .check_browser import capture, press, snapshot, start


def finished(page):
    page.wait_for_selector("#console[open]", state="visible", timeout=90000)
    page.wait_for_selector("#comparisonBody tr", state="visible")
    assert page.locator("#console").evaluate("e=>e.scrollWidth<=e.clientWidth")


def verify(page, html, dest, software):
    url = html.resolve().as_uri()
    page.goto(url + "#vehicle=ball&axis=0,1,0")
    start(page, software)
    assert page.input_value("#vehicle") == "ball"
    assert page.input_value("#turnAxis") == "15"
    assert page.locator("#turnAxis option").count() == 26
    page.click("#binding")
    for action, key in [("stabilize", "j"), ("pure", "u")]:
        page.click(f'[data-action="{action}"]')
        press(page, key)
        assert page.inner_text(f'[data-action="{action}"] kbd') == key.upper()
    page.click("#close")
    page.click("#settings")
    page.select_option("#scale", "3")
    page.select_option("#positionLimit", "0.25")
    page.select_option("#velocityLimit", "0.025")
    page.select_option("#tolerance", "0.35")
    page.click("#biasSettings summary")
    page.locator("#weight-time").focus()
    press(page, "End")
    assert page.text_content("#portion-time") == "66.7%"
    page.reload()
    start(page, False)
    page.click("#settings")
    assert page.input_value("#weight-time") == "100"
    assert page.input_value("#positionLimit") == "0.25"
    assert page.input_value("#velocityLimit") == "0.025"
    assert page.input_value("#tolerance") == "0.35"
    assert page.inner_text('[data-key="pure"]') == "U"
    page.click("#biasSettings summary")
    snapshot(page, dest / "weights.png")
    page.click("#resetBias")
    assert page.text_content("#portion-time") == "50%"
    page.select_option("#positionLimit", "0.5")
    page.select_option("#velocityLimit", "0.05")
    page.select_option("#tolerance", "0.2")
    page.click('[data-pane="bindings"]')
    page.click("#restore")
    page.click("#close")
    press(page, "Shift+y")
    finished(page)
    assert page.locator("#alternatives tr").count() == 4
    assert "快速转姿" in page.text_content("#comparisonTitle")
    assert "预计用时" in page.text_content("#strategyName")
    snapshot(page, dest / "fast.png")
    data = capture(page, dest, "fast")
    assert data["trial_boost"] and data["turn_axis"] == [0, 1, 0]
    assert data["selections"][0][0]["choice"]["objective"] == "time"
    page.click("#ranking summary")
    assert page.locator("#ranked tr").count() == data["selections"][0][-1]["choice"]["eligible"]
    times = page.locator("#ranked td:nth-child(3)").all_text_contents()
    assert list(map(float, times)) == sorted(map(float, times))
    page.click("#ranking summary")
    fast, normal, pure, fixed = data["comparison"]
    assert fast["mode"] == normal["mode"] == "mixed" and not normal["fast"]
    assert fast["concurrent_s"] > 0 and fast["settled_s"] > 0
    assert fast["settled_s"] < pure["settled_s"] and pure["equivalent_kg"] == 0
    assert fixed["mode"] == "fixed"
    page.click("#repeatTest")
    finished(page)
    data = capture(page, dest, "normal")
    assert data["comparison"][:2] == [normal, fast]
    assert data["selections"][0][0]["choice"]["objective"] == "balanced"
    page.click("#ranking summary")
    prices = page.locator("#ranked td:nth-child(2)").all_text_contents()
    assert len(prices) > 1 and list(map(float, prices)) == sorted(map(float, prices))
    snapshot(page, dest / "ranking.png")
    page.click("#ranking summary")
    assert data["initial_bias"] == [50, 20, 15, 15]
    page.click("#reverseBoost")
    finished(page)
    assert page.is_visible("#responseChart") and not page.is_visible("#turnPlot")
    assert page.locator("#responseChart svg path").count() >= 5
    data = capture(page, dest, "reverse")
    assert data["reversal_boost"] and data["mode"] == "reverse"
    forward, back = data["translation"][0]
    assert forward["duration_s"] == 6 and back["duration_s"] == 12
    assert forward["onset_s"] > 0 and back["onset_s"] > 0
    page.click("#close")
    page.wait_for_function("document.getElementById('resumeLabel').textContent.includes('换向')")
    page.select_option("#vehicle", "zaku")
    page.wait_for_function("document.getElementById('installed').textContent==='4'")
    page.click("#compare")
    page.click("#example")
    finished(page)
    assert page.is_visible("#turnPlot")
    assert page.locator("#turnPlot svg path").count() >= 10
    page.locator("#inspectTime").focus()
    press(page, "End")
    assert page.text_content("#atTime") == "18.00 s"
    press(page, "Home")
    assert page.text_content("#atTime") == "0.00 s"
    page.locator("#turnPlot svg").hover(position=dict(x=160, y=30))
    assert page.text_content("#atTime") != "0.00 s"
    snapshot(page, dest / "transient.png")
    data = capture(page, dest, "example")
    a = data["comparison"][0]
    assert a["concurrent_s"] > 0 and a["settled_s"] > 0
    assert a["peak_m"] <= data["turn_limit_m"]
    assert a["dv_m_s"] < data["turn_limit_m_s"] < a["peak_m_s"]
    page.click("#home")
    page.wait_for_function(
        "!!document.pointerLockElement && Number(document.querySelector('#speed').textContent)===0"
    )
    page.keyboard.down("w")
    page.wait_for_function("Number(document.querySelector('#speed').textContent)>.5")
    page.keyboard.up("w")
    press(page, "b")
    page.wait_for_selector('#pure[aria-pressed="true"]', state="attached")
    page.mouse.down()
    page.wait_for_selector("#brake.lit", state="attached")
    page.mouse.move(516, 246)
    page.wait_for_timeout(500)
    page.mouse.up()
    page.wait_for_selector("#brake:not(.lit)", state="attached")
    press(page, "Escape")
    page.wait_for_function("!document.pointerLockElement")
    page.click("#compare")
    data = capture(page, dest, "coast")
    ball = data["finish"][0]["ballistic"]
    assert ball["impulse_Ns"] == ball["max_dv_m_s"] == ball["max_dH_Nms"] == 0
    assert ball["max_error_m"] < 1e-8 and max(map(abs, ball["velocity_m_s"])) > 0.1
    assert any(row[4]["stabilize"] for row in data["trace_20Hz"])
    page.goto("about:blank")
    page.goto(url + "#vehicle=zaku&mode=pure")
    start(page, False)
    page.wait_for_selector('#pure[aria-pressed="true"]', state="attached")
    page.click("#trial")
    finished(page)
    assert page.is_disabled("#reverseBoost") and not page.is_visible("#example")
    data = capture(page, dest, "pure")
    assert [x["mode"] for x in data["comparison"]] == ["pure", "pure", "locked"]
    assert data["completion_s"][0] > 0 and data["completion_s"][1] is None
    assert all(x["total_Ns"] == 0 for x in data["finish"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--software", action="store_true")
    args = parser.parse_args()
    args.folder.mkdir(parents=True, exist_ok=True)
    errors = []
    with sync_playwright() as pw:
        browser = camera(pw)
        page = browser.new_page(viewport=dict(width=1360, height=880), accept_downloads=True)
        page.on("pageerror", lambda e: errors.append(str(e)[:250]))
        page.on(
            "request", lambda req: errors.append(req.url[:128]) if req.url.startswith("http") else None
        )
        try:
            verify(page, args.input, args.folder, args.software)
            assert not errors, errors
        except Exception:
            print(errors)
            page.screenshot(path=args.folder / "error.png")
            raise
        finally:
            browser.close()
    print("Checked six cockpit exports and two modes with no external requests.")


if __name__ == "__main__":
    main()
