"""Exercise the offline numerical page and the optional local archive in Chrome."""

import argparse
import json
import shutil
from pathlib import Path

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "results/twin/profiles/ms"
KEYS = ("zeong", "rx78", "zaku", "ball", "oggo")


def run(browser, archive=None, mounted=None, capture=None, private=False):
    p = browser.new_page(viewport={"width": 1440, "height": 1050})
    p.set_default_timeout(70000)
    issues = []
    readings = []
    p.on("pageerror", lambda e: issues.append(str(e)))
    p.on("console", lambda m: issues.append(m.text[:300]) if m.type == "error" else None)
    p.on(
        "request", lambda r: issues.append(r.url) if r.url.startswith(("http://", "https://")) else None
    )

    def choose(group, name):
        p.locator(f'#{group} [data-value="{name}"]').click()
        assert p.locator(f'#{group} [data-value="{name}"]').get_attribute("aria-pressed") == "true"

    def verify(label):
        if not archive and not private:
            return
        p.locator("#verify").click()
        fit = p.locator("#fit")
        print(label, fit.inner_text(), flush=True)
        assert fit.get_attribute("data-ok") == "true", (label, fit.inner_text(), issues)
        n = int(fit.get_attribute("data-hand-count"))
        hand = float(fit.get_attribute("data-hand-peak"))
        if label.startswith(("zeong", "rebaked")):
            assert n == 32 and hand < 0.00002, (n, hand)
        readings.append(
            dict(
                label=label,
                peak_m=float(fit.get_attribute("data-residual")),
                hand_vertices=n,
                hand_residual_m=hand,
            )
        )

    def load(path):
        p.set_input_files("#folder" if path.is_dir() else "#zip", str(path.resolve()))
        p.wait_for_function(
            """()=>document.querySelector('#status').dataset.error==='true'||(document.querySelector('#looks [data-value=skin]').getAttribute('aria-pressed')==='true'&&document.querySelector('#status').textContent.includes('仅在本机'))"""
        )
        assert p.locator("#status").get_attribute("data-error") != "true", (
            p.locator("#status").inner_text(),
            issues,
        )

    def capture_stage(name):
        if capture:
            p.locator("#stage").screenshot(path=capture / (name + ".png"))

    def layout():
        assert p.evaluate("document.documentElement.scrollWidth<=innerWidth+1")
        assert p.locator("#failure").is_hidden()
        assert p.evaluate("""()=>{
          const b=document.querySelector('canvas').getBoundingClientRect()
          return document.elementFromPoint(b.x+b.width/2,b.y+b.height/2).tagName==='CANVAS'
        }""")

    page = ROOT / ".local-study" / "registered" / "index.html" if private else BASE / "index.html"
    p.goto(page.as_uri() + ("" if private else "#craft=zeong&view=hand"))
    p.wait_for_selector('#stage[data-ready="true"]')
    layout()
    if private:
        loaded = set(p.locator('script[id^="local-"]').evaluate_all("nodes=>nodes.map(e=>e.id)"))
        bodies = {"local-" + k for k in KEYS}
        equipped = bodies | {"local-gear-zaku", "local-gear-rx78"}
        assert loaded in (bodies, equipped, equipped | {"local-shield-rx78"})
        assert "本机预载" in p.locator("#status").inner_text()
        assert p.locator('#looks [data-value="skin"]').get_attribute("aria-pressed") == "true"
        assert not p.locator("#show").is_checked()
        verify("zeong private startup")
        choose("scenes", "hand")
        p.locator("#show").check()
    else:
        assert p.locator('script[id^="local-"]').count() == 0
    if archive and not private:
        p.set_input_files(
            "#zip", {"name": "invalid.glb", "mimeType": "model/gltf-binary", "buffer": b"invalid"}
        )
        p.wait_for_function("()=>document.querySelector('#status').dataset.error==='true'")
        assert p.locator("#looks [data-value=mechanics]").get_attribute("aria-pressed") == "true"
        await_status = "#looks [data-value=skin][aria-pressed=true]"
        load(archive)
        p.wait_for_selector(await_status)
    if archive or private:
        verify("zeong docked")
        capture_stage("docked")
        p.locator("#focus").click()
        capture_stage("joint")
        choose("ports", "hand_1_r")
        verify("zeong right hand")
        capture_stage("joint_r")
        for entry in ("raw", "apart", "free_l", "free_r", "free_lr", "free_lr_power", "mounted"):
            choose("assembly", entry)
            verify("zeong " + entry)
            if entry == "raw":
                capture_stage("original")
            if entry == "apart":
                capture_stage("interface")
            if entry.startswith("free_"):
                assert p.locator("#ports button").count() == 15
                p.locator("#stops button").nth(1).click()
                verify("zeong " + entry + " withdrawal")
                assert "已退销" in p.locator("#reading").inner_text()
                if entry == "free_lr_power":
                    p.locator("#stops button").nth(2).click()
                    verify("zeong unit thrust")
                    assert "12.500" in p.locator("#detail").inner_text()
                    assert "正在喷射" in p.locator("#detail").inner_text()
                    choose("ports", "hand_1_l")
                    assert "有遮挡" in p.locator("#detail").inner_text()
                    p.locator("#stops button").nth(3).click()
                    assert "4 / 4" in p.locator("#reading").inner_text()
                    p.locator("#stops button").nth(4).click()
                    choose("ports", "hand_3_l")
                    verify("zeong unit braking")
                    assert "正在喷射" in p.locator("#detail").inner_text()
                    p.locator("#stops button").nth(5).click()
                    choose("ports", "hand_2_r")
                    verify("zeong final braking")
                    assert "正在喷射" in p.locator("#detail").inner_text()
                    capture_stage("powered")
                p.locator("#stops button").last.click()
                verify("zeong " + entry + " separated")
                if entry == "free_lr":
                    capture_stage("separated")
                choose("looks", "overlay")
                verify("zeong " + entry + " separated overlay")
                choose("looks", "skin")
        choose("scenes", "ready")
        p.locator("#show").uncheck()
        capture_stage("zeong")
        p.locator("#show").check()
    for k in KEYS:
        choose("vehicles", k)
        if archive or private:
            p.wait_for_selector("#looks [data-value=skin][aria-pressed=true]")
        choose("scenes", "ready")
        if archive or private:
            verify(k + " ready")
            if capture:
                p.locator("#show").uncheck()
                capture_stage(k)
                p.locator("#show").check()
                if k in ("rx78", "zaku"):
                    p.locator("#cant").check()
                capture_stage(k + "_ports")
                if k in ("rx78", "zaku"):
                    p.locator("#cant").uncheck()
            if k in ("rx78", "zaku"):
                p.locator("#cant").check()
                verify(k + " aimed")
                p.locator("#cant").uncheck()
            choose("looks", "overlay")
            verify(k + " overlay")
            if k in ("ball", "zeong"):
                capture_stage(k + "_overlay")
            choose("looks", "mechanics")
            choose("looks", "skin")
        choose("scenes", "datum")
        if archive or private:
            verify(k + " zero")
        for mode in ("shape", "exit", "impact"):
            choose("scenes", mode)
            p.locator("#stops button").nth(2).click()
            assert int(p.locator("#time").input_value()) > 0
            if archive or private:
                verify(k + " " + mode)
                if mode == "impact" and k == "zeong":
                    choose("looks", "mechanics")
                    capture_stage("contact")
                    choose("looks", "skin")
                if mode == "shape" and k in ("zeong", "rx78"):
                    capture_stage(k + "_stroke")
            if mode == "exit":
                p.locator("#stops button").nth(1).click()
                assert p.locator("#stamp").inner_text().startswith("11.20")
                if k == "rx78":
                    capture_stage("retreat")
                p.locator("#stops button").last.click()
                assert "无动力保持" in p.locator("#reading").inner_text()
            p.locator("#spin").check()
            p.locator("#spin").uncheck()
            layout()
        choose("scenes", "field")
        choose("configs", "old")
        choose("configs", "_ms")
        p.locator("#stage canvas").click()
        assert "2,562" in p.locator("#direction").inner_text()
        if k == "ball":
            capture_stage("field")
        choose("scenes", "ready")
    choose("scenes", "exit")
    p.locator("#play").click()
    p.wait_for_function("()=>document.querySelector('#time').valueAsNumber>0")
    p.locator("#play").click()
    if archive and mounted and not private:
        load(mounted)
        choose("scenes", "hand")
        verify("rebaked mounted")
        choose("assembly", "raw")
        verify("rebaked to raw")
        choose("assembly", "free_r")
        p.locator("#stops button").last.click()
        verify("rebaked one hand")
        choose("scenes", "exit")
        p.locator("#stops button").nth(2).click()
        verify("rebaked exit")
    for w in [940, 740, 480, 360, 320]:
        p.set_viewport_size({"width": w, "height": 950})
        layout()
        if w == 360 and capture:
            p.screenshot(path=capture / "mobile.png", full_page=True)
    assert not issues, issues
    # A body-only inspection must not replace the full mounted-rig evidence.
    if readings and (private or mounted):
        (BASE / ("private_checks.json" if private else "view_checks.json")).write_text(
            json.dumps(readings, indent=2) + "\n"
        )
    p.close()
    print(f"Offline verification passed, {len(readings)} mesh checks")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--archive", type=Path)
    cli.add_argument("--mounted", type=Path)
    cli.add_argument("--capture", type=Path)
    cli.add_argument("--private", action="store_true")
    args = cli.parse_args()
    if args.capture:
        args.capture.mkdir(parents=True, exist_ok=True)
    with sync_playwright() as engine:
        b = engine.chromium.launch(
            executable_path=shutil.which("google-chrome") or shutil.which("chromium"),
            headless=True,
            args=["--enable-unsafe-swiftshader", "--disable-dev-shm-usage"],
        )
        run(b, **vars(args))
        b.close()
