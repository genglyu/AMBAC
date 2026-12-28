"""Inspect revised numerical records against the user-supplied skins in Chrome."""

import argparse
import json
import shutil
from pathlib import Path

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/twin/profiles/ms"
SHOTS = """.top,.legend,.camera,#triad{visibility:hidden}"""


def run(browser, archive=None, capture=False, private=False):
    page = browser.new_page(viewport={"width": 1440, "height": 1050})
    page.set_default_timeout(35000)
    issues = []
    checked = []
    page.on("pageerror", lambda e: issues.append(str(e)))
    page.on("console", lambda m: issues.append(m.text[:250]) if m.type == "error" else None)
    page.on(
        "request", lambda r: issues.append(r.url) if r.url.startswith(("http://", "https://")) else None
    )
    loc = page.locator

    def choose(group, value):
        b = loc(f'#{group} [data-value="{value}"]')
        b.click()
        assert b.get_attribute("aria-pressed") == "true", (group, value)

    def seek(stamp):
        page.get_by_role("button", name=stamp, exact=True).click()

    def verify(scene):
        assert not issues, issues
        assert loc("#failure").is_hidden()
        assert page.evaluate("document.documentElement.scrollWidth<=innerWidth+1")
        if not archive and not private:
            return
        loc("#verify").click()
        fit = loc("#fit")
        record = fit.evaluate("(e)=>({...e.dataset})")
        assert record["ok"] == "true" and float(record["residual"]) < 0.001, (scene, fit.inner_text())
        if scene.startswith("rx78"):
            assert int(record["shoulderCount"]) == 4 and float(record["shoulderPeak"]) < 0.00001
        if scene.startswith("zeong"):
            assert int(record["handCount"]) == 32 and float(record["handPeak"]) < 0.000002
        checked.append(dict(scene=scene, stamp=loc("#stamp").inner_text(), **record))

    def shot(label):
        if capture:
            loc("#stage").screenshot(path=OUT / "figures" / ("lab_" + label + ".png"), style=SHOTS)

    source = ROOT / ".local-study/registered/index.html" if private else OUT / "index.html"
    page.goto(source.as_uri() + "#craft=rx78&view=guard&case=ambac&t=2")
    page.wait_for_selector("#stage[data-ready=true]")
    if archive and not private:
        page.set_input_files("#folder" if archive.is_dir() else "#zip", str(archive.resolve()))
        page.wait_for_selector("#looks [data-value=skin][aria-pressed=true]")
    choose("scenes", "guard")
    for case in ("ambac", "branch", "isolated", "rcs", "branch_rcs"):
        choose("variants", case)
        if case == "branch":
            assert "6.40 / 6.40" in loc("#stamp").inner_text()
        seek("起点")
        assert "盾牌遮挡" in loc("#detail").inner_text()
        for mark in ("起点", "肩口让开", "外展", "转盾", "就位", "滑行结束"):
            seek(mark)
            verify("rx78_guard_" + case + "_" + mark)
            assert ("0 / 2" if mark == "起点" else "2 / 2") in loc("#reading").inner_text()
            if case == "ambac" and mark in ("起点", "外展", "就位"):
                shot({"起点": "side", "外展": "lift", "就位": "guard"}[mark])
        if case == "ambac":
            loc("#focus").click()
            shot("grille")
            loc("#reset").click()
        base = OUT / "trim/guard"
        tag = case
        if case.startswith("branch"):
            base = base / "branch"
            tag = "ambac" if case == "branch" else "rcs"
            assert "左肩外展轴" in loc("#detail").inner_text()
        expected = json.loads((base / "results.json").read_text())[tag]["fuel_kg"]
        assert f"{expected:.2f} kg" in loc("#reading").inner_text()
    for vehicle, count in dict(rx78=10, zaku=4, ball=15, oggo=10, zeong=19).items():
        if vehicle != "rx78":
            choose("vehicles", vehicle)
        choose("scenes", "trim")
        if archive or private:
            page.wait_for_selector("#looks [data-value=skin][aria-pressed=true]")
        assert loc("#ports button").count() == count
        for case in ["screen", "spin", "brief"] + (["deployed"] if vehicle == "zeong" else []):
            choose("variants", case)
            if vehicle == "zaku" and case == "brief":
                seek("擦流")
                assert "短暂擦过" in loc("#detail").inner_text()
                shot("edge")
            for mark in ("起点", "制动", "转姿", "滑行结束"):
                seek(mark)
                verify(vehicle + "_trim_" + case + "_" + mark)
                if mark == "制动" and case == "screen":
                    shot(vehicle)
            if case == "deployed":
                seek("转姿")
                choose("ports", "back_r")
                assert "相对收拢位" in loc("#detail").inner_text()
                shot("deploy")
                loc("#focus").click()
                shot("rear")
                loc("#reset").click()
        choose("scenes", "field")
        assert "2,562 / 2,562" in loc("#direction").inner_text()
        choose("configs", "visible")
        assert "2,562 / 2,562" not in loc("#direction").inner_text()
        if vehicle == "rx78":
            choose("configs", "cover")
            assert "0.436" in loc("#reading").inner_text()
            choose("configs", "sealed")
            assert "0.264" in loc("#reading").inner_text()
            choose("configs", "branch")
            assert "0.467" in loc("#reading").inner_text()
        print(vehicle, len(checked), flush=True)
    choose("scenes", "tether")
    selection = json.loads((OUT / "tether/trade/selection.json").read_text())
    loc("#trade summary").click()
    assert loc("#trade-plans button").count() == len(selection["pareto"])
    for preference, ref in selection["best"].items():
        loc(f'#trade-presets [data-mode="{preference}"]').click()
        assert loc("#trade-best").get_attribute("data-ref") == ref
        loc("#trade-plans button").first.click()
        seek("锁合")
        verify("zeong_trade_" + preference)
        result = json.loads((OUT / "tether/trade" / ref / "result.json").read_text())
        assert f"{result['total_fuel_kg']:.2f} kg" in loc("#reading").inner_text()
    for e in loc("#weights input").all():
        e.fill("0")
    assert not loc("#trade-plans button").count()
    loc("#weight-t").fill("1")
    assert loc("#trade-best").get_attribute("data-ref") == selection["best"]["rapid"]
    loc('#trade-presets [data-mode="balanced"]').click()
    loc("#reserve").fill("10")
    assert loc("#trade-best").get_attribute("data-ref") == "cruise_far_1700"
    loc("#reserve").fill("45")
    assert not loc("#trade-plans button").count()
    loc("#reserve").fill("0")
    for ref in selection["pareto"]:
        tag = "economy" if ref == "cruise_mid_1700" else ref
        loc(f'#trade-plans [data-ref="{tag}"]').click()
        seek("驻留")
        verify("zeong_trade_" + tag)
    loc("#trade summary").click()
    for case in ("dual", "left", "economy", "quick", "reach"):
        choose("variants", case)
        for mark in ("起点", "退销", "点火", "驻留", "回收", "滑入", "捕获", "锁合"):
            seek(mark)
            verify("zeong_tether_" + case + "_" + mark)
            if case == "dual":
                if mark in ("起点", "驻留", "捕获"):
                    shot({"起点": "braced", "驻留": "wire", "捕获": "capture"}[mark])
                if mark == "驻留":
                    assert "24.07" in loc("#reading").inner_text()
                    choose("ports", "hand_3_r")
                    assert "右缆张力" in loc("#reading").inner_text()
                    loc("#focus").click()
                    shot("pod")
                    loc("#reset").click()
                    choose("ports", "hand_1_l")
                if mark == "锁合":
                    assert "机械锁合" in loc("#reading").inner_text()
            if case == "reach" and mark == "驻留":
                shot("reach")
        loc("#trace").click()
        assert 0 < float(loc("#time").input_value()) < int(loc("#time").get_attribute("max"))
        if archive or private:
            choose("looks", "overlay")
            verify("zeong_tether_" + case + "_overlay")
            choose("looks", "mechanics")
            choose("looks", "skin")
    seek("起点")
    loc("#rate").select_option("4")
    loc("#play").click()
    page.wait_for_function("()=>Number(document.querySelector('#time').value)>0")
    loc("#play").click()
    loc("#trade summary").click()
    for width in (1080, 935, 740, 480, 360, 320):
        page.set_viewport_size({"width": width, "height": 900})
        seek("驻留")
        verify("zeong_mobile_" + str(width))
    if checked:
        (OUT / "trim" / ("skin_private.json" if private else "skin_checks.json")).write_text(
            json.dumps(checked, ensure_ascii=False, indent=2) + "\n"
        )
    assert not issues, issues
    print("Recovered revisions, no network requests.", len(checked))
    page.close()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--archive", type=Path)
    cli.add_argument("--capture", action="store_true")
    cli.add_argument("--private", action="store_true")
    args = cli.parse_args()
    if args.capture and not (args.archive or args.private):
        cli.error("Supply the local models when capturing")
    with sync_playwright() as engine:
        browser = engine.chromium.launch(
            executable_path=shutil.which("google-chrome") or shutil.which("chromium"),
            headless=True,
            args=["--enable-unsafe-swiftshader", "--disable-dev-shm-usage"],
        )
        run(browser, **vars(args))
        browser.close()
