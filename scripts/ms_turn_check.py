"""Verify mobile recovery and equipment playback offline on the supplied meshes."""

import argparse
import json
import shutil
from pathlib import Path
from zipfile import ZipFile

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/twin/profiles/ms"
SHOTS = ".top,.camera,.legend,#triad{visibility:hidden}#stage{border-radius:0}"


def check(browser, archive=None, private=False, capture=False):
    p = browser.new_page(
        viewport={"width": 1440, "height": 1080}, device_scale_factor=1.5 if capture else 1
    )
    p.set_default_timeout(35000)
    issues = []
    p.on("console", lambda msg: issues.append(msg.text[:250]) if msg.type == "error" else None)
    p.on("pageerror", lambda e: issues.append(str(e)))
    p.on(
        "request", lambda r: issues.append(r.url) if r.url.startswith(("http://", "https://")) else None
    )
    loc = p.locator
    mesh = bool(private or archive)
    records = []

    def select(group, k):
        node = loc(f'#{group} [data-value="{k}"]')
        node.click()
        assert node.get_attribute("aria-pressed") == "true", (group, k, issues)

    def seek(title):
        p.get_by_role("button", name=title, exact=True).click()

    def grab(label):
        if capture:
            loc("#stage").screenshot(path=OUT / "figures" / ("turn_" + label + ".png"), style=SHOTS)

    def verify(label, accessory=False):
        assert not issues and loc("#failure").is_hidden(), (label, issues)
        assert p.evaluate("document.documentElement.scrollWidth<=innerWidth+1"), label
        view = loc("#reading").inner_text()
        assert view and "NaN" not in view and "undefined" not in view
        if not mesh:
            return
        loc("#verify").click()
        info = loc("#fit").evaluate("(e)=>({...e.dataset})")
        assert info["ok"] == "true" and float(info["residual"]) < 0.001, (label, info)
        if accessory:
            assert (
                int(info["gearCount"]) >= 6
                and max(float(info[n]) for n in ("gripError", "gearPeak")) < 0.00002
            ), (label, info)
        else:
            assert int(info["handCount"]) == 32 and float(info["handPeak"]) < 0.000002, (label, info)
        records.append(dict(scene=label, stamp=loc("#stamp").inner_text(), **info))

    source = ROOT / ".local-study/registered/index.html" if private else OUT / "index.html"
    p.goto(source.as_uri() + "#craft=zeong&view=turn&case=turn&t=22.2")
    p.wait_for_selector("#stage[data-ready=true]")
    assert loc("#stamp").inner_text().startswith("22.20")
    if archive and not private:
        p.set_input_files("#folder" if archive.is_dir() else "#zip", str(archive.resolve()))
        p.wait_for_selector("#looks [data-value=skin][aria-pressed=true]")
    revisions = {
        "redirect": "redirect/v3_w1",
        "inbound": "bridge/medium_268",
        "reserve": "reserve/large_308",
        "via": "via/h01/via",
        "margin": "via/margin/u15/via",
    }
    for name in ("turn", "wide", "economy", "split", "swap", "failure", *revisions):
        select("variants", name)
        select("camera-mode", "world")
        assert loc("#paths").is_visible() and loc("#trade").is_hidden()
        r = json.loads((OUT / "turn" / revisions.get(name, name) / "result.json").read_text())
        if name in revisions:
            c = r["change"]
            seek("新指令")
            assert loc("#stamp").inner_text().startswith(f"{c['order']['request_s']:.2f}")
            assert "收到指令" in loc("#reading").inner_text()
            seek("接入")
            assert loc("#stamp").inner_text().startswith(f"{c['effective_s']:.2f}")
            verify("new_order" if name == "redirect" else name + "_order")
            if name == "redirect":
                assert "更改航向" in loc("#reading").inner_text()
            elif name in ("via", "margin"):
                seek("中间点")
                assert loc("#stamp").inner_text().startswith("38.80")
                assert "再次展开" in loc("#reading").inner_text()
                note = loc("#note").inner_text()
                if name == "via":
                    assert "49.32、0.55" in note and "H01" in note and "12.8 秒" in note
                    grab("via")
                else:
                    assert "0.65、0.11" in note and "U15 未参与调参" in note
                    assert "20.0 秒" in note and "0.103，-0.630，0.896" in note
                verify(name + "_second_extension")
            else:
                assert "收缆改向" in loc("#reading").inner_text()
                if name == "reserve":
                    assert "1.77 / 0.87 m/s" in loc("#reading").inner_text()
                    seek("左放右收")
                    assert loc("#stamp").inner_text().startswith("39.52")
                    assert "-0.35 / 0.23 m/s" in loc("#reading").inner_text()
                    assert "左放右收" in loc("#reading").inner_text()
                    verify("reversing_winch")
                    grab("reserve")
                    for metric, hint in [
                        ("drive", "上收下放"),
                        ("bend", "上限 20°"),
                        ("force", "左缆张力"),
                    ]:
                        loc("#metric").select_option(metric)
                        assert hint in loc("#trace").inner_text()
                        assert loc("#stamp").inner_text().startswith("39.52")
                        assert "NaN" not in loc("#trace").inner_html()
                        assert loc("#trace polyline").count() == 2 and loc("#trace rect").count() == 1
                        assert "381." in loc("#needle").get_attribute("transform")
                        verify("reserve_metric_" + metric)
                    seek("左侧换向")
                    assert loc("#stamp").inner_text().startswith("42.63")
                    verify("resuming_haul")
                else:
                    assert "1.20 / 0.49 m/s" in loc("#reading").inner_text()
                    grab("inbound")
                for side, label in [("l", "左跟踪"), ("r", "右跟踪")]:
                    seek(label)
                    assert loc("#stamp").inner_text().startswith(f"{c['inertial_s'][side][1]:.2f}")
                    assert "跟踪接口" in loc("#reading").inner_text()
                    verify(name + "_" + side + "_settle")
        for button in ("起点", "左驻留", "右收缆", "变向完成", "锁合"):
            seek(button)
            verify(name + button)
            if name == "redirect" and button == "锁合":
                grab("redirect")
            if name == "turn" and button in ("左驻留", "变向完成", "锁合"):
                grab({"左驻留": "station", "变向完成": "bend", "锁合": "end"}[button])
        v = loc("#reading").inner_text()
        assert (
            f"{r['final_speed_m_s']:.3f}" in v and f"{r['total_fuel_kg']:.2f}" in v and "机械锁合" in v
        ), v
        for side in ("l", "r"):
            select("camera-mode", side)
            seek("左捕获" if side == "l" else "右捕获")
            verify(name + "_close_" + side)
            assert (
                f"{1000 * r['hands'][side]['arrival']['radial_m']:.1f} mm"
                in loc("#reading").inner_text()
            )
            if name == "turn":
                grab(side + "catch")
                loc("#time").evaluate(
                    "(node)=>{node.value=+node.value-5;node.dispatchEvent(new Event('input'))}"
                )
                grab(side + "entry")
        select("camera-mode", "follow")
        seek("左驻留")
        verify(name + "_follow")
        if name == "turn":
            grab("follow")
        assert loc("#paths").is_hidden()
        if name == "split":
            loc("#spin").check()
            verify("locked camera")
            grab("split")
            loc("#spin").uncheck()
        if name == "failure":
            select("ports", "chest_l")
            assert "故障" in loc("#detail").inner_text()
            loc("#show").uncheck()
    select("camera-mode", "world")
    if mesh:
        select("looks", "overlay")
        verify("turn_overlay")
        select("looks", "mechanics")
        select("looks", "skin")
    loc("#trace").click()
    assert 0.0 < float(loc("#time").input_value()) < float(loc("#time").get_attribute("max"))
    loc("#rate").select_option("4")
    loc("#play").click()
    p.wait_for_function("()=>+document.querySelector('#time').value>35")
    loc("#play").click()
    for w in (1060, 780, 468, 360, 320):
        p.set_viewport_size({"width": w, "height": 940})
        verify("turn_mobile_" + str(w))
    p.set_viewport_size({"width": 1440, "height": 1080})
    for key in ("rx78", "zaku"):
        select("vehicles", key)
        if mesh:
            p.wait_for_selector("#looks [data-value=skin][aria-pressed=true]")
        select("scenes", "gear")
        for item, reg in json.loads((OUT / "gear" / key / "registration.json").read_text())[
            "items"
        ].items():
            select("variants", item)
            label = key + "_" + item
            if not reg["rigid"]:
                assert loc("#clock").is_hidden()
                verify(label, True)
                grab(label)
                continue
            for step in ("起点", "抬臂", "就位", "滑行结束"):
                seek(step)
                verify(label + "_" + step, True)
                if step == "就位":
                    grab(label)
            select("strategy", "reuse")
            verify(label + "_reuse", True)
            assert loc("#stamp").inner_text().startswith("5.40")
            select("strategy", "loaded")
            if mesh:
                select("looks", "overlay")
                verify(label + "_overlay", True)
                if item == "rifle" and key == "rx78":
                    grab("grip")
                select("looks", "skin")
        p.set_viewport_size({"width": 320, "height": 920})
        verify(key + "_mobile", True)
        p.set_viewport_size({"width": 1440, "height": 1080})
    if archive and not private:
        member = "models/MS-06.glb"
        if archive.is_dir():
            buf = (archive / member).read_bytes()
        else:
            with ZipFile(archive) as z:
                buf = z.read(member)
        p.set_input_files(
            "#zip",
            dict(name="MS-06.glb", mimeType="model/gltf-binary", buffer=buf),
        )
        p.wait_for_selector("#looks [data-value=skin][aria-pressed=true]")
        p.wait_for_function(
            "()=>document.querySelector('#status').textContent.includes('已载入本地 MS-06')"
        )
        assert "缺少装备" in loc("#gear-hint").inner_text()
    assert not issues, issues
    if records:
        (OUT / "turn" / ("skin_private.json" if private else "skin_checks.json")).write_text(
            json.dumps(records, ensure_ascii=False, indent=2) + "\n"
        )
    print("Checked mobile recovery and loads", len(records), "mesh checks. Offline.")
    p.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path)
    parser.add_argument("--private", action="store_true")
    parser.add_argument("--capture", action="store_true")
    a = parser.parse_args()
    if a.capture and not (a.archive or a.private):
        parser.error("Capture requires the measured GLBs")
    with sync_playwright() as pw:
        b = pw.chromium.launch(
            executable_path=shutil.which("google-chrome") or shutil.which("chromium"),
            args=["--enable-unsafe-swiftshader", "--disable-dev-shm-usage"],
        )
        check(b, **vars(a))
        b.close()
