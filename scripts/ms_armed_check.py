"""Offline browser audit of split poses, payload transforms and continued braking."""

import argparse
import json
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

import numpy as np
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/twin/profiles/ms"
FOLDER = OUT / "armed"
SHOTS = ".top,.camera,.legend,#triad{visibility:hidden}#stage{border-radius:0}"


def check(browser, archive=None, private=False, capture=False):
    page = browser.new_page(
        viewport={"width": 1440, "height": 1080}, device_scale_factor=1.6 if capture else 1
    )
    page.set_default_timeout(40000)
    issues = []
    page.on("console", lambda m: issues.append(m.text[:220]) if m.type == "error" else None)
    page.on("pageerror", lambda e: issues.append(str(e)))
    page.on(
        "request", lambda r: issues.append(r.url) if r.url.startswith(("http://", "https://")) else None
    )
    loc = page.locator
    source = ROOT / ".local-study/registered/index.html" if private else OUT / "index.html"
    page.goto(source.as_uri() + "#craft=rx78&view=armed&case=rifle&action=throw&t=7.6")
    page.wait_for_selector("#stage[data-ready=true]")
    if archive:
        if archive.is_dir():
            with TemporaryDirectory() as tmp:
                bad = Path(tmp) / "models"
                bad.mkdir()
                (bad / "RX-78.glb").write_bytes(b"not the study")
                page.set_input_files("#folder", tmp)
                page.wait_for_selector("#status[data-error=true]")
                assert "缺少" in loc("#status").inner_text() or "不符" in loc("#status").inner_text()
                assert loc("#looks [data-value=mechanics]").get_attribute("aria-pressed") == "true"
        page.set_input_files("#folder" if archive.is_dir() else "#zip", str(archive.resolve()))
        page.wait_for_function("""()=>document.querySelector('#status').dataset.error==='true'
            || document.querySelector('#looks [data-value=skin]').getAttribute('aria-pressed')==='true'""")
        assert loc("#status").get_attribute("data-error") != "true", loc("#status").inner_text()
        if archive.is_dir():
            assert "文件夹" in loc("#status").inner_text()
    assert loc("#stamp").inner_text().startswith("7.600 /")
    mesh = bool(private or archive)
    has_plate = (
        mesh and "盾牌" in loc("#status").inner_text() and "缺少盾牌" not in loc("#status").inner_text()
    )
    if archive:
        if archive.is_dir():
            members = {p.relative_to(archive).as_posix() for p in archive.glob("equipment/*.glb")}
        else:
            with ZipFile(archive) as z:
                members = set(z.namelist())
        assert has_plate == bool({"equipment/RX-78-2.glb", "equipment/RX-78-2-shield.glb"} & members)
    if capture:
        (OUT / "figures").mkdir(exist_ok=True, parents=True)
    if not private:
        assert loc('script[id^="local-"]').count() == 0
    results = []

    def pick(group, k):
        node = loc(f'#{group} [data-value="{k}"]')
        node.click()
        assert node.get_attribute("aria-pressed") == "true", (group, k, issues)

    def inspect(item, action, t, record):
        loc("#time").fill(str(t))
        actual = float(loc("#time").input_value())
        assert np.isclose(t, actual, atol=0.00001), (t, actual)
        reading = loc("#reading").inner_text()
        assert (
            not issues
            and loc("#failure").is_hidden()
            and "NaN" not in reading
            and "undefined" not in reading
        ), (reading, issues)
        state = json.loads(loc("#stage").get_attribute("data-plate"))
        assert state["free"] == (action != "keep" and t >= (7.52 if action == "early" else 7.6))
        if not state["free"] or action == "open":
            assert max(state["error"], state["turn"]) < 1e-5
        if action in ("throw", "gentle", "standard", "early") and t >= 8.16:
            assert state["error"] > 1
        if record is not None:
            time = t if t <= 12.16 else t - 12.16
            j = np.argmin(abs(record["t"] - time))
            np.testing.assert_allclose(state["world"], record["shield"][j, :3], rtol=0, atol=2e-6)
        if mesh:
            loc("#verify").click()
            fit = loc("#fit").evaluate("e=>({...e.dataset})")
            assert (
                fit["ok"] == "true" and int(fit["gearCount"]) >= 6 and int(fit["shoulderCount"]) == 4
            ), (item, action, t, fit)
            assert max(float(fit[k]) for k in ("gripError", "gearPeak", "shoulderPeak")) < 2e-5, fit
            if has_plate:
                assert int(fit["plateCount"]) >= 6, fit
                assert max(float(fit[k]) for k in ("platePeak", "socketError")) < 2e-5, fit
        else:
            fit = {}
        results.append(dict(item=item, action=action, t=t, plate=state, fit=fit))
        return reading

    def shot(title):
        if capture:
            loc("#stage").screenshot(path=OUT / "figures" / ("armed_" + title + ".png"), style=SHOTS)

    def optional(sub):
        name = FOLDER / sub / "flight.npz"
        if not name.is_file():
            return None
        with np.load(name) as z:
            return dict(t=z["t"], shield=z["shield"])

    for item in ("rifle", "launcher", "hilt"):
        pick("variants", item)
        for action in ("throw", "gentle", "keep", "open", "standard"):
            before = loc("#time").input_value()
            pick("action", action)
            assert loc("#time").input_value() == before
            record = optional(Path("standard") / item if action == "standard" else Path(item) / action)
            times = [0, 3.2, 7.598, 7.6, 7.602, 8.16, 10.2, 12.16]
            for t in times:
                reading = inspect(item, action, t, record)
                if t == 12.16:
                    assert "0.000 kg" in reading
                    assert {
                        "throw": "-0.200",
                        "standard": "-0.200",
                        "gentle": "-0.100",
                        "keep": "0.000",
                        "open": "0.000",
                    }[action] in reading
                if action == "standard" and item == "rifle" and t == 3.2:
                    shot("standard")
                if action == "throw":
                    if t == 3.2:
                        shot(item + "_guard")
                    if item == "rifle" and t in (0, 7.6, 8.16, 10.2, 12.16):
                        shot({0: "start", 7.6: "unlock", 8.16: "cut", 10.2: "drift", 12.16: "end"}[t])
            if action in ("throw", "gentle"):
                loc("#brake").check()
                assert loc("#time").input_value() == "12.16"
                after = optional(Path("stop") / (item + "_" + action))
                inspect(item, action, 12.2, after)
                reading = inspect(item, action, 16.4, after)
                assert "避盾制动" in reading and "0.000 kg" not in reading
                if item == "rifle" and action == "throw":
                    shot("brake")
                finish = float(loc("#time").get_attribute("max"))
                assert "制动后滑行" in inspect(item, action, finish, after)
                loc("#brake").uncheck()
                assert loc("#time").input_value() == "12.16"
            else:
                assert loc("#brake-label").is_hidden()
    pick("variants", "rifle")
    pick("action", "throw")
    loc("#stops").get_by_text("最近点", exact=True).click()
    assert loc("#stamp").inner_text().startswith("7.388")
    if mesh:
        pick("looks", "overlay")
        inspect("rifle", "throw", 7.388, optional("rifle/throw"))
        shot("overlay")
    pick("looks", "mechanics")
    shot("boxes")
    if mesh:
        pick("looks", "skin")
    for v in ("plate", "hull", "latch", "front", "both"):
        loc("#framing").select_option(v)
        inspect("rifle", "throw", 10.2, optional("rifle/throw"))
        if v == "latch":
            for name, t in (("latch", 0), ("free", 7.75)):
                inspect("rifle", "throw", t, optional("rifle/throw"))
                shot(name)
            assert "支架留在臂上" in loc("#gear-hint").inner_text()
        if v == "front":
            for action, root in (("standard", "standard/rifle"), ("throw", "rifle/throw")):
                pick("action", action)
                inspect("rifle", action, 3.2, optional(root))
                shot("front_" + action)
            assert "测试窗" in loc("#gear-hint").inner_text()
    pick("action", "early")
    loc("#framing").select_option("latch")
    collision = optional("recontact/boss-080_2")
    inspect("rifle", "early", 7.518, optional("rifle/throw"))
    for t in (7.52, 7.582, 7.583, 7.6, 7.631, 7.65, 8.16, 10.2, 12.16):
        reading = inspect("rifle", "early", t, collision)
        if t == 7.6:
            assert "支架接触" in reading
            shot("contact")
        if t == 12.16:
            assert "1462.7 N·s" in reading and "-0.181" in reading, reading
    loc("#stops").get_by_text("撞扣", exact=True).click()
    assert loc("#stamp").inner_text().startswith("7.583")
    loc("#framing").select_option("both")
    loc("#brake").check()
    feedback = optional("recontact/feedback/boss_stop")
    assert "避盾制动" in inspect("rifle", "early", 16.4, feedback)
    assert "制动后滑行" in inspect("rifle", "early", 21.12, feedback)
    for width in (320, 390, 768, 1080):
        page.set_viewport_size({"width": width, "height": 950})
        assert page.evaluate("document.documentElement.scrollWidth<=innerWidth+1"), width
    pick("variants", "launcher")
    assert loc('#action [data-value="early"]').count() == 0
    assert loc('#action [data-value="throw"]').get_attribute("aria-pressed") == "true"
    pick("scenes", "gear")
    assert loc("#stage").get_attribute("data-plate") is None and loc("#action").is_hidden()
    assert not issues, issues
    if mesh:
        name = "private" if private else "folder" if archive.is_dir() else "zip"
        if not has_plate:
            name += "_proxy"
        (FOLDER / f"skin_{name}.json").write_text(
            json.dumps(results, ensure_ascii=False, indent=2) + "\n"
        )
    print("Checked", len(results), "shield samples in 16 actions and 7 braking sequences. Offline.")
    page.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    options = parser.add_mutually_exclusive_group()
    options.add_argument("--archive", type=Path)
    options.add_argument("--private", action="store_true")
    parser.add_argument("--capture", action="store_true")
    opt = parser.parse_args()
    if opt.capture and not (opt.archive or opt.private):
        parser.error("Capture requires the supplied files")
    with sync_playwright() as pw:
        browser = pw.chromium.launch(
            executable_path=shutil.which("google-chrome") or shutil.which("chromium"),
            args=["--enable-unsafe-swiftshader", "--disable-dev-shm-usage"],
        )
        check(browser, **vars(opt))
        browser.close()
