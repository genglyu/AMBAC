"""Browser smoke checks against the self-contained file, including mobile."""

import shutil
import sys
import tempfile
from pathlib import Path
from threading import Thread

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]


def check_online(browser):
    sys.path.insert(0, str(ROOT))
    from ambac.server import Handler, ThreadingHTTPServer

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        page = browser.new_page(viewport={"width": 1200, "height": 800})
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto(f"http://127.0.0.1:{server.server_port}/")
        page.wait_for_function("!!window.lab")
        page.locator("#openPlanner").click()
        assert page.locator("#offline").is_hidden()
        page.locator('[name="yaw"]').fill("27")
        page.locator('[name="pitch"]').fill("14")
        page.locator('[name="roll"]').fill("-26")
        page.locator("dialog summary").click()
        page.locator('[name="refine"]').select_option("0")
        page.locator('[name="ax"]').fill("35")
        page.locator('[name="motor"]').select_option("hybrid")
        page.locator("#solve").click()
        page.wait_for_function("lab.current.name.startsWith('run_')", timeout=30000)
        page.evaluate("lab.seek(1)")
        assert page.evaluate("lab.current.stats.hold_error_deg < 1e-3")
        assert page.evaluate("lab.current.stats.final_omega_deg_s < 1e-3")
        assert page.evaluate("lab.current.targetEuler") == [27, 14, -26]
        assert page.evaluate("lab.current.startEuler") == [0, 0, 35]
        assert page.locator("#angle").inner_text() == "0.00"
        assert page.locator("#rows tr").count() == 1
        page.locator("#openPlanner").click()
        page.locator('[name="wx"]').fill("2")
        page.locator('[name="wy"]').fill("-1")
        page.locator('[name="wz"]').fill("3")
        page.locator('[name="motor"]').select_option("ambac")
        page.locator("#solve").click()
        page.wait_for_function("document.querySelector('#status').textContent.includes('总角动量')")
        page.locator('[name="motor"]').select_option("jets")
        page.locator('[name="fixed"]').check()
        page.locator("#solve").click()
        page.wait_for_function(
            "lab.current.stats.fixed_axes && lab.current.stats.initial_H_Nms>1000", timeout=30000
        )
        assert page.evaluate(
            "lab.current.stats.hold_error_deg < 1e-3 && lab.current.stats.peak_jet_N<=1000"
        )
        assert page.evaluate("lab.current.initialSpin") == [2, -1, 3]
        assert page.evaluate("lab.current.stats.peak_gimbal_deg === 0")
        assert page.evaluate("lab.scene.jets.filter(j=>j.visible).length>4")
        page.locator("#atlas").click()
        page.wait_for_function("document.querySelectorAll('#matrix button').length===266")
        page.locator('#effort [data-k="36"]').click()
        assert "--refine 36" in page.locator("#cmd").inner_text()
        assert "43.03" in page.locator("#rows").inner_text()
        for width, height in ((390, 844), (320, 650), (1440, 900)):
            page.set_viewport_size({"width": width, "height": height})
            assert page.evaluate("document.documentElement.scrollWidth<=innerWidth")
        page.screenshot(path=ROOT / "results" / "directions" / "preview.png", full_page=True)
        page.locator('#effort [data-k="0"]').click()
        page.locator('#mode [data-k="hybrid"]').click()
        page.locator('#measure [data-k="mass"]').click()
        page.locator("#matrix button").last.click()
        assert "−Z" in page.locator("#matrix button[aria-pressed=true]").inner_text()
        page.locator("#matrix button").last.press("ArrowUp")
        assert "-75°" in page.locator("#axis").inner_text()
        page.locator("#matrix button").last.click()
        page.locator("#pass").click()
        page.wait_for_function("document.querySelector('dialog')?.open")
        assert page.locator('[name="yaw"]').input_value() == "-90"
        assert page.locator('[name="motor"]').input_value() == "hybrid"
        assert page.locator('[name="refine"]').input_value() == "0"
        page.locator("#solve").click()
        page.wait_for_function("lab.current.name.startsWith('run_')")
        assert abs(page.evaluate("lab.current.stats.target_angle_deg") - 90) < 1e-7
        assert page.evaluate("lab.current.stats.hold_error_deg < .001")
        assert not errors, errors
        page.close()
    finally:
        server.shutdown()
        thread.join(timeout=3)
        server.server_close()


def check_continuous(browser, errors):
    page = browser.new_page(viewport={"width": 1280, "height": 900})
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.goto((ROOT / "results" / "divert" / "index.html").as_uri())
    page.wait_for_function("!!window.lab && !!lab.scene?.width")
    assert page.evaluate("lab.u===0")
    assert "原目标" in page.locator("#changeTarget").inner_text()
    assert "17°" in page.locator("#goal").inner_text()
    page.evaluate("lab.seek(lab.current.switchAt+.01)")
    assert "新目标" in page.locator("#changeTarget").inner_text()
    assert "-24°" in page.locator("#goal").inner_text()
    page.evaluate("lab.seek(1)")
    assert page.evaluate("lab.scene.target.quaternion.angleTo(lab.scene.live.quaternion)<.00001")
    page.close()
    for directory, first, second in [
        ("route", "waypoint1", "waypoint2"),
        ("feedback", "p10_dry_ambac_0", "p10_dry_ambac_1"),
    ]:
        page = browser.new_page(viewport={"width": 1280, "height": 900})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto((ROOT / "results" / directory / "index.html").as_uri())
        page.wait_for_function("!!window.lab && !!lab.scene?.width")
        assert page.evaluate("lab.current.name") == first
        assert page.evaluate("lab.u===0")
        page.evaluate("lab.seek(.9999)")
        page.locator("#playBtn").click()
        page.wait_for_function("!document.querySelector('#coast').hidden")
        page.wait_for_function("name=>lab.current.name===name", arg=second)
        assert page.evaluate("lab.current.stats.hold_error_deg < 0.03")
        if directory == "feedback":
            assert page.locator(".model-tag small").inner_text() == "60.345 t"
            page.evaluate("lab.select('p10_dry_jets_2')")
            assert float(page.locator("#speed").input_value()) == 0.25
        page.close()


def check():
    errors = []
    with sync_playwright() as pw, tempfile.TemporaryDirectory() as tmp:
        browser = pw.chromium.launch(
            executable_path=shutil.which("google-chrome"), args=["--enable-unsafe-swiftshader"]
        )
        page = browser.new_page(viewport={"width": 1440, "height": 900})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("request", lambda r: errors.append(r.url) if r.url.startswith("http") else None)
        page.goto((ROOT / "index.html").as_uri())
        page.wait_for_function("!!window.lab && !!lab.scene?.width")
        assert page.evaluate("lab.scene.u===lab.u && lab.u>0")
        page.evaluate("lab.seek(.34)")
        page.screenshot(path=ROOT / "results" / "preview.png")
        assert page.evaluate("lab.current.rig==='spatial'")
        page.locator("#openPlanner").click()
        assert page.locator("#offline").is_visible()
        assert "--goal 17 -21 33" in page.locator("#command").inner_text()
        page.locator("#dismiss").click()
        page.evaluate("lab.select('axes_deep',.25)")
        assert page.evaluate("lab.scene.jets.filter(g=>g.visible).length > 4")
        assert page.evaluate("lab.current.stats.fixed_axes === true")
        assert page.locator('tr[data-name="deep"]').count() == 0
        page.locator("#openPlanner").click()
        assert "--fixed-axes" in page.locator("#command").inner_text()
        page.locator("#dismiss").click()
        page.evaluate("lab.select('vector',.34)")
        for i in [0, 1, 2, 3]:
            page.locator("#presets button").nth(i).click()
            values = page.locator("#rows tr td:last-child").all_inner_texts()
            assert values == sorted(values, key=float)
        for mode in ("joints", "power", "momentum", "error", "angle"):
            page.locator(f'[data-mode="{mode}"]').click()
        page.evaluate("lab.seek(1)")
        assert page.locator("#angle").inner_text() == "0.00"
        assert page.evaluate("lab.scene.target.quaternion.angleTo(lab.scene.live.quaternion)<.00001")
        with page.expect_download() as info:
            page.locator("#exportData").click()
        three = Path(tmp) / "3d.csv"
        info.value.save_as(three)
        header, *rows = three.read_text().splitlines()
        assert "knee_r_deg" in header and len(rows) == 480 + 1
        assert all(len(row.split(",")) == len(header.split(",")) for row in rows)
        page.evaluate("lab.select('limbs',.34)")
        page.locator("#playBtn").click()
        page.wait_for_function("lab.u>.35")
        page.locator("#playBtn").click()
        page.locator("#rewind").click()
        assert page.evaluate("lab.u===0")
        page.locator("#time").press("End")
        assert page.locator("#angle").inner_text() == "15.00"
        page.locator("#nextBtn").click()
        assert page.evaluate("lab.current.name==='jets'")
        page.locator("#previous").click()
        page.locator("#scenario").select_option("hybrid")
        page.evaluate("lab.seek(.5)")
        for mode in ("joints", "power", "momentum", "angle"):
            page.locator(f'[data-mode="{mode}"]').click()
            page.locator("#plot").click(position={"x": 95, "y": 50})
        assert page.evaluate("0<lab.u && lab.u<.5")
        page.locator("#view").click()
        page.locator('[data-view="top"]').click()
        page.locator("#resetCamera").click()
        for flag in ("ring", "trailBtn"):
            button = page.locator("#" + flag)
            button.click()
            assert button.get_attribute("aria-pressed") == "false"
            button.click()
        for rig in ("wheel", "platform", "humanoid"):
            page.locator(f'[data-rig="{rig}"]').click()
            assert page.evaluate("lab.current.rig") == rig
        page.locator('[data-filter="all"]').click()
        assert page.locator("#rows tr").count() == 19
        page.locator('tr[data-name="reverse"] button').click()
        assert page.evaluate("lab.current.name==='reverse'")
        page.evaluate("lab.seek(1)")
        assert page.locator("#angle").inner_text() == "-15.00"
        with page.expect_download() as info:
            page.locator("#exportData").click()
        dest = Path(tmp) / "export.csv"
        info.value.save_as(dest)
        assert len(dest.read_text().splitlines()) == 402
        for width, height in [(1366, 768), (1024, 760), (820, 1050), (390, 844), (320, 620)]:
            page.set_viewport_size({"width": width, "height": height})
            page.wait_for_timeout(50)
            assert page.evaluate("document.documentElement.scrollWidth<=innerWidth"), width
            for name in ("turn", "platform", "wheel", "vector", "inverted"):
                page.evaluate("key=>lab.select(key,.47)", name)
                assert page.evaluate("document.documentElement.scrollWidth<=innerWidth"), (name, width)
        page.set_viewport_size({"width": 1600, "height": 960})
        count = page.evaluate("""() => {
          for(const c of lab.db.cases){
            lab.select(c.name,0);
            for(const u of [0,.43,1]){
              lab.seek(u);
              const i=Math.floor(u*c.count)*c.stride;
              const t=u*c.count%1;
              const value=j=>c.frames[i+j]*(1-t)+c.frames[Math.min(i+c.stride,c.stride*c.count)+j]*t;
              for (let b=0;b<c.bodies;b++){
                const pos=lab.scene.robot[b].position;
                if(pos.toArray().some((x,k)=>Math.abs(x-value(15+7*b+k))>1e-6))
                  throw Error(c.name+' body mismatch');
                if(Math.abs(lab.scene.robot[b].quaternion.length()-1)>1e-6)
                  throw Error(c.name+' bad quaternion');
              }
              if(u===1 && Math.abs(parseFloat(document.querySelector('#angle').textContent)-
                  (c.rig==='spatial'?c.stats.attitude_error_deg:c.pitch?c.stats.pitch_deg:c.stats.yaw_deg))>.0051)throw Error(c.name+' readout');
            }
          }
          return lab.db.cases.length;
        }""")
        page.close()
        check_continuous(browser, errors)
        check_online(browser)
        assert not errors, errors
        print(
            f"Verified playback of {count} cases, CSV export, camera, charts, mobile and offline loading."
        )
        browser.close()


if __name__ == "__main__":
    check()
