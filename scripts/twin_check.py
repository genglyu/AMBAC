"""Offline Chromium checks of the twin viewer, including custom flights."""

import argparse
import csv
from pathlib import Path

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
DEFAULT = ROOT / "results" / "twin" / "index.html"


def check(path, shots=None):
    if shots:
        shots.mkdir(exist_ok=True, parents=True)
    errors = []
    with sync_playwright() as p:
        browser = p.chromium.launch(
            channel="chrome", args=["--no-sandbox", "--enable-unsafe-swiftshader"]
        )
        page = browser.new_page(viewport={"width": 1280, "height": 720})
        page.set_default_timeout(30000)
        page.on("pageerror", lambda e: errors.append(str(e)[:200]))
        page.on("console", lambda m: errors.append(m.text[:200]) if m.type == "error" else None)
        page.on(
            "request",
            lambda r: errors.append(r.url[:200]) if r.url.startswith(("http:", "https:")) else None,
        )
        page.goto(path.resolve().as_uri())
        page.wait_for_function("window.ready===true")
        ev = page.evaluate
        ids = ev("Object.keys(lab.cases)")
        first = ev("current")
        custom = ids == ["custom"]
        if not custom:
            assert len(ids) == 86 and first == "rx78_vector"
        for k in ids:
            fields = ev(
                """async k=>{
               const record=lab.cases[k], m=record.meta, t=m.total_s*.38;
               await lab.select(k,t);
               const a=lab.at(t), end=lab.at(lab.duration);
               const ok=a.every(Number.isFinite)&&end.every(Number.isFinite)&&
                    Math.abs(m.fuel_kg-end[40])<.002&&Math.abs(m.work_kJ-end[41])<.01 &&
                    lab.stage.rig.paint.bones.length===20&&lab.stage.rig.blocks.bones.length===20;
               return [window.current,document.querySelector('#tasks').value,ok,
                  end.length,42+m.ports.length+3*(m.gimbal?.ids.length||0),lab.stage.renderer.info.render.triangles];
             }""",
                k,
            )
            assert fields[:3] == [k, k, True] and fields[3] == fields[4] and fields[5] > 1000, (
                k,
                fields,
            )
        print("Verified replay frames", len(ids), flush=True)
        ev("k=>lab.select(k,0)", first)
        page.click("#help")
        assert page.locator("#details a").count() == (2 if custom else 3)
        page.keyboard.press("Escape")
        page.click("#survey")
        if not custom:
            assert page.locator("#table tbody tr").count() == 3
            page.select_option("#subset", "motion")
            assert page.locator("#table tbody tr").count() == 4
            old = page.locator("#table").inner_text()
            page.select_option("#cost", "fast")
            assert old != page.locator("#table").inner_text()
            page.select_option("#subset", "omni")
            assert page.locator("#table tbody tr").count() == 9
            assert page.locator("#authority tbody tr").count() == 6
            page.select_option("#subset", "tempo")
            assert page.locator("#table tbody tr").count() == 9
            page.select_option("#subset", "gimbal")
            assert page.locator("#table tbody tr").count() == 12
            page.select_option("#subset", "retime")
            assert page.locator("#table tbody tr").count() == 9
            page.select_option("#subset", "mixed")
            assert page.locator("#table tbody tr").count() == 10
            page.select_option("#subset", "all")
        assert page.locator("#table tbody tr").count() == len(ids)
        page.click('[data-open="' + first + '"]')
        page.wait_for_function("!document.querySelector('#panel').open")
        if not custom:
            for n, port in (
                ("rx78_vector", 0),
                ("zaku_vector", 2),
                ("kit_vector", 8),
                ("rx78_range", 0),
            ):
                ev("id=>lab.select(id,8.6)", n)
                page.click("#portCam")
                page.select_option("#portSelect", str(port))
                angle, limit, shown = ev(
                    "()=>{lab.render();return [lab.stage.portAngle,lab.stage.portLimit,lab.stage.guide.visible]}"
                )
                assert shown and angle <= limit + 0.001
                assert (limit == 0) == (n == "rx78_range")
                assert page.locator("#portFocus").is_visible()
                assert "kN" in page.locator("#portThrust").text_content()
            ev("k=>lab.select(k,0)", first)
        for k in ("rear", "wide", "follow"):
            page.click(f'button[data-cam="{k}"]')
            assert ev("lab.stage.mode") == k
        for k in ("blocks", "paint"):
            page.click(f'button[data-look="{k}"]')
            assert ev("lab.stage.look") == k
        for k in ("vectors", "plumes"):
            page.click("#" + k)
            assert ev("lab.stage." + k) == (k == "vectors")
            page.click("#" + k)
        page.click("#rewind")
        page.click("#play")
        page.wait_for_function("lab.time>0.01")
        ev("lab.play(false); lab.seek(0); document.activeElement.blur()")
        page.keyboard.press("Shift+ArrowRight")
        assert ev("lab.time") == 1
        page.keyboard.press("Home")
        assert ev("lab.time") == 0
        page.click("#next")
        assert ev("lab.time") > 0
        page.click("#prev")
        for k in ("speed", "leg", "work", "power", "rotation", "thrust"):
            page.select_option("#metric", k)
            assert "NaN" not in page.locator("#scale").text_content()
        with page.expect_download() as handle:
            page.click("#data")
        download = handle.value
        with download.path().open() as f:
            rows = list(csv.reader(f))
        n, w = ev("lab.cases[current].shape")
        assert download.suggested_filename == first + "_playback.csv"
        assert len(rows) == n + 1 and all(len(row) == w + 3 for row in rows)
        assert abs(float(rows[-1][0]) - ev("lab.duration")) < 1e-6
        if not custom:
            for k in ("zaku", "rx78", "kit"):
                page.click(f'button[data-rig="{k}"]')
                page.wait_for_function("k=>current===k+'_vector'", arg=k)
        ev("lab.seek(lab.duration*.235);lab.render()")
        for width, height in [
            (1440, 900),
            (1280, 720),
            (1024, 680),
            (855, 695),
            (768, 960),
            (390, 844),
            (360, 760),
            (320, 740),
        ]:
            page.set_viewport_size(dict(width=width, height=height))
            ev("new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(()=>resolve(0))))")
            issue = ev("""()=>{
             const r=x=>document.querySelector(x).getBoundingClientRect();
             const overlaps=(a,b)=>a.x<b.right&&a.right>b.x&&a.y<b.bottom&&a.bottom>b.y;
             const faults=[];
             if(document.documentElement.scrollWidth>innerWidth+1)faults.push(['width',document.documentElement.scrollWidth]);
             for(const [a,b] of [['#data','#survey'],['#data','#rigs'],['#rigs','#survey'],['#looks','#tasklabel'],['#rewind','#next'],['.actions','.buttons']]){
              if(overlaps(r(a),r(b)))faults.push([a,b]);
             }
             if(r('#scene canvas').width<200||r('#scene canvas').height<300)faults.push(['scene']);
             return faults;
             }""")
            if shots:
                page.screenshot(path=shots / f"viewport_{width}.png", full_page=True)
            if issue:
                errors.append((width, issue))
        browser.close()
    if errors:
        raise AssertionError(errors)
    print("Passed offline navigation, metrics, CSV, controls and 8 viewport sizes", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("path", type=Path, default=DEFAULT, nargs="?")
    ap.add_argument("--screens", type=Path)
    args = ap.parse_args()
    check(args.path, args.screens)
