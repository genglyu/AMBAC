"""Browser audit of the payload, surface, exit and mobility laboratories."""

import csv
import json
from pathlib import Path

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/twin"
SIZES = [
    (1440, 920),
    (1280, 720),
    (1024, 768),
    (875, 754),
    (840, 950),
    (480, 810),
    (390, 844),
    (320, 670),
]


def widths(p, tab=None):
    for w, h in SIZES:
        p.set_viewport_size(dict(width=w, height=h))
        p.wait_for_timeout(85)
        issues = p.evaluate("""()=>{
          const issues=[];
          if(document.documentElement.scrollWidth>innerWidth+1)issues.push(['overflow',document.documentElement.scrollWidth]);
          for (const el of document.querySelectorAll('header a,header button,.settings button,.settings select,.segments button,.actions button,.buttons button')){
             const box=el.getBoundingClientRect();
             if(!box.width||!box.height||el.disabled)continue;
             if(box.left<-.5||box.right>innerWidth+1)issues.push(['outside',el.outerHTML.slice(0,45)]);
             const x=box.left+box.width/2,y=box.top+box.height/2;
             if(y>0&&y<innerHeight&& !el.contains(document.elementFromPoint(x,y)))issues.push(['covered',el.outerHTML.slice(0,45)]);
          }
          return issues;
        }""")
        assert not issues, (w, h, tab, issues)
    p.set_viewport_size(dict(width=1280, height=760))


def verify_equipment(p):
    p.goto((OUT / "equipment.html").as_uri())
    p.wait_for_function("!!window.payloadLab")
    assert p.locator("#tasks option").count() == 15
    for case in (
        "guard",
        "arm_only",
        "escort",
        "high",
        "sidestep",
        "retreat",
        "compound",
        "boosted",
        "unbraked",
        "swing",
        "passive",
        "keep",
        "radial",
        "brake",
        "balanced",
    ):
        result = p.evaluate(
            """key=>{
          const l=window.payloadLab;l.select(key,0);
          const t=l.meta.total_s;const open=l.sample(0),held=l.sample(.8),end=l.sample(t);l.go(t);
          const valid=held[58]>.999&&held[59]>.999&&open[58]<.001&&open[59]<.001&&end[59]>.999&&
            Math.abs(end[58]-(l.meta.release_s===null?1:0))<.001&&Math.abs(end[56]-l.meta.fuel_kg)<1e-4&&
            Math.abs(end[57]-l.meta.work_kJ)<1e-4;
          return [l.key,valid,l.stage.renderer.info.render.triangles,document.querySelector('#shoulder').textContent]
        }""",
            case,
        )
        assert result[:2] == [case, True] and result[2] > 10000, result
        assert ("遮挡" in result[3]) == (case in ("passive", "keep"))
    for t, w in [(1.80, True), (3.816, True), (3.818, False)]:
        p.evaluate("t=>payloadLab.go(t)", t)
        assert ("遮挡" in p.locator("#shoulder").text_content()) == w
    for name in ("guard", "compound", "balanced"):
        p.evaluate("n=>payloadLab.select(n,2.8)", name)
        p.click("#compare")
        assert p.locator("#panel").is_visible()
        if name == "guard":
            assert p.locator("#details svg").count() == 4
            assert "85.8" in p.locator("#shadow").text_content()
        p.keyboard.press("Escape")
    for cam in ["front", "left", "right", "plate", "wide"]:
        p.click(f'[data-cam="{cam}"]')
    for mode in ["blocks", "paint"]:
        p.click(f'[data-look="{mode}"]')
    with p.expect_download() as download:
        p.click("#data")
    with download.value.path().open() as f:
        rows = list(csv.reader(f))
    assert len(rows) > 330 and len(rows[0]) == len(rows[-1])
    for name in ("survey", "help"):
        p.click("#" + name)
        p.keyboard.press("Escape")
    widths(p, "equipment")
    print("Passed 15 payload states, grip, shoulder occlusion, equipment cameras and exports")


def verify_atlas(p):
    p.goto((OUT / "mobility.html").as_uri())
    p.wait_for_function("!!window.atlas")
    assert p.evaluate("atlas.globe.mode") == "sphere"
    folders = [OUT / "mobility", OUT / "mobility/morphologies"]
    refs = [r for f in folders for r in json.loads((f / "envelopes.json").read_text())["cases"]]
    for prefix, file in [
        ("design", OUT / "profiles/fields.json"),
        ("mount", folders[-1] / "mounts/summary.json"),
    ]:
        for row in json.loads(file.read_text())["cases"]:
            pose = prefix + "_" + row["pose"]
            refs.append(
                dict(
                    key=row["key"],
                    pose=pose,
                    id=row["key"] + "_" + pose + "_500",
                    delay_s=0.5,
                    min_m_s2=row["min_m_s2"],
                )
            )
    assert len(refs) == 128
    result = p.evaluate(
        """rows=>{
      const missed=[];
      for (const [k,pose,delay,id,minimum] of rows) {
        atlas.change(k,pose);document.querySelector('[data-delay="'+delay+'"]').click();
        if(atlas.field.id!==id||document.querySelector('#summary b').textContent!==minimum.toFixed(3)||
           atlas.globe.renderer.info.render.triangles<20000)missed.push(id);
      }return missed;
    }""",
        [[r["key"], r["pose"], round(r["delay_s"] * 1000), r["id"], r["min_m_s2"]] for r in refs],
    )
    assert not result, result
    p.evaluate("atlas.change('oggo','design_deployed')")
    assert p.locator("#comparison tbody tr").count() == 5
    assert "0.40" in p.locator("#fitTip").text_content()
    assert "oggo_deployed" in p.locator("#fitLink").get_attribute("href")
    p.evaluate("atlas.change('zeong','mount_projected')")
    assert p.locator("#comparison tbody tr").count() == 3
    p.select_option("#vehicle", "rx78")
    p.select_option("#stance", "ready")
    p.click('[data-delay="500"]')
    for mode in ["polar", "flat", "sphere"]:
        p.click(f'[data-mode="{mode}"]')
        assert p.evaluate("atlas.globe.mode") == mode
        p.click('[data-axis="weak"]')
        assert p.locator("#pickValue b").text_content() == "0.206"
        p.click('[data-axis="peak"]')
        assert p.locator("#pickValue b").text_content() == "8.588"
    p.select_option("#stance", "separating")
    assert "遮挡" in p.locator("#warning").text_content()
    with p.expect_download() as download:
        p.click("#download")
    with download.value.path().open(encoding="utf-8-sig") as f:
        rows = list(csv.reader(f))
    assert len(rows) == 10243 and abs(sum(float(r[3]) for r in rows[1:]) - 1) < 1.0e-5
    p.click("#guide")
    p.keyboard.press("Escape")
    widths(p, "field")
    p.click('[data-tab="mission"]')
    assert p.locator("#missionTable tbody tr").count() == 3
    assert (
        p.evaluate("""()=>{
      let count=0;
      for(const opt of document.querySelectorAll('#missionName option')){
        atlas.selectMission(opt.value);
        count+=document.querySelectorAll('#missionTable tbody tr').length
      }return count
    }""")
        == 86
    )
    p.select_option("#missionName", "vector_fast")
    p.select_option("#metricName", "4")
    with p.expect_download() as download:
        p.click("#missionSave")
    with download.value.path().open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 3 and float(rows[0]["radius_min_m"]) > 8.0
    p.click('[data-ring="cargo"]')
    assert "70.97" in p.locator("#turnTable").text_content()
    p.click('[data-ring="cover"]')
    assert p.locator("#turnTable tbody tr").count() == 4
    assert "54.24" in p.locator("#turnTable").text_content()
    widths(p, "mission")
    p.click('[data-tab="forms"]')
    assert "468.00" in p.locator("#longTable").text_content()
    p.click('[data-pref="zero"]')
    assert p.locator("#choiceTable").text_content().count("纯 AMBAC") == 3
    p.click('[data-pref="fast"]')
    assert p.locator("#choiceTable").text_content().count("快速姿控") == 3
    p.click('[data-mount="opposed"]')
    p.locator("#drumSlider").focus()
    p.keyboard.press("End")
    assert "111.36" in p.locator("#drumForces").text_content()
    p.click('[data-roll="90"]')
    assert "12.16 s" in p.locator("#rollTimes").text_content()
    widths(p, "forms")
    p.goto((OUT / "mobility.html").as_uri() + "#ball_matched_500")
    p.wait_for_function("window.atlas?.field?.id==='ball_matched_500'")
    assert p.locator('[data-delay="0"]').is_disabled()
    print(
        "Passed 128 acceleration fields, 86 mission profiles, radius, CSV, preferences and roll controls"
    )


def verify_operations(p):
    p.goto((OUT / "operations.html").as_uri())
    p.wait_for_function("!!window.opLab")
    assert p.locator("#tasks option").count() == 117
    failed = p.evaluate("""()=>{
       const l=window.opLab,fail=[];
       for(const [name,val] of Object.entries(l.cases)){
           l.select(name);const m=l.meta;
           l.go(l.extent);const f=l.sample(l.extent);
           const w=m.total_s;
           const stop=l.sample(w);
           if(!(f.every(Number.isFinite)&&Math.abs(f[41]-m.work_kJ)<.001&&
                Math.abs(f[40]-m.fuel_kg)<.001&&l.stage.renderer.info.render.triangles>10000))fail.push([name,'end']);
           if(val.group==='depletion'){
             if(!m.stable!==(m.mode==='replay')||Math.abs(f.at(-4)+m.fuel_kg-60000)>.01||
                 Math.abs(f.at(-3)-m.end_angle_deg)>.0001||Math.abs(stop.at(-2)-m.final_com_shift_m)>.0001||
                 Math.abs(stop.at(-3)-m.cut_angle_deg)>.0001)fail.push([name,'tank']);
           }
           if(val.group==='surface'){
             if(m.kind==='jump'&&Math.abs(l.sample(m.apex_s)[29]-m.apex_m)>.001)fail.push([name,'apex']);
           }else{
             if(Math.abs(m.rear_m+stop[27])>.001)fail.push([name,'travel']);
             if(m.distance_goal_m===null){
                 const a=l.sample(w-1),b=m.gimbal.ids.reduce((x,j)=>x+a[42+j],0);
                 if(Math.abs(b-560000)>1.)fail.push([name,'boost',b]);
             }
           }
       }
       return fail;
    }""")
    assert not failed, failed
    p.select_option("#tasks", "turn_now")
    p.click("#survey")
    assert p.locator("#speedTrade [data-trial]").count() == 61
    for limit in (37, 50, 60, 65, 71):
        p.locator("#separation").fill(str(limit))
        assert p.evaluate(
            """limit=>{
        const a=opLab.cases;
        const best=a[document.querySelector('#usePlan').dataset.jump].meta;
        return best.stages[1].rear_m>=limit&&Object.values(a).filter(({meta:m})=>
            m.exit_course?.handover_s&&m.stages[1].rear_m>=limit
        ).every(({meta:m})=>m.exit_course.final_speed_m_s<=best.exit_course.final_speed_m_s+1e-6);
        }""",
            limit,
        )
    p.click("#usePlan")
    assert p.evaluate("opLab.key") == "fire_120"
    p.select_option("#tasks", "pack_replay")
    p.evaluate("opLab.go(24.72)")
    p.click("#other")
    assert p.evaluate("opLab.key==='pack_adapt'&&Math.abs(opLab.time-24.72)<0.0001")
    p.select_option("#tasks", "rx_gate")
    p.evaluate("opLab.go(24.0)")
    for target, title in (("zaku_gate", "小腿"), ("kit_gate", "腿足"), ("rx_gate", "脚底")):
        p.click("#other")
        assert p.evaluate("opLab.key") == target
        assert p.evaluate("opLab.time") == 24.0
        assert title in p.locator("#meters").inner_text()
        assert p.locator("#meters b").all_inner_texts()[:2] == ["440.0", "120.0"]
    for name in (
        "arc",
        "fire_120",
        "flip_60",
        "left",
        "shift",
        "pack_adapt",
        "pack_replay",
        "rx_gate",
        "zaku_gate",
        "kit_gate",
    ):
        p.select_option("#tasks", name)
        p.locator("#steps button").nth(2).click()
        for cam in ("wide", "body", "follow"):
            p.click(f'[data-cam="{cam}"]')
        for mode in ("blocks", "paint"):
            p.click(f'[data-look="{mode}"]')
        p.click("#vectors")
        p.click("#vectors")
        p.click("#survey")
        assert p.locator("#details table tr").count() > 6
        p.keyboard.press("Escape")
        p.click("#help")
        p.keyboard.press("Escape")
        with p.expect_download() as download:
            p.click("#data")
        with download.value.path().open() as f:
            rows = list(csv.reader(f))
        assert len(rows) > 300 and len(rows[0]) == len(rows[-1]), (name, len(rows[0]), len(rows[-1]))
        if name == "kit_gate":
            for value in ("split", "shoulder", "hip", "valves"):
                p.select_option("#metric", value)
            assert "kit2_r_N" in rows[0] and "calf3_l_N" in rows[0]
        if name.startswith("pack_"):
            assert rows[0][-3:] == ["mass_kg", "attitude_error_deg", "com_shift_m"]
            for value in ("shift", "shoulder", "fuel", "error"):
                p.select_option("#metric", value)
        p.click("#other")
        assert p.evaluate("opLab.key") != name
        if name in ("arc", "left"):
            widths(p, name)
    p.click("#rewind")
    p.click("#play")
    p.wait_for_function("opLab.time>0.1")
    p.click("#play")
    assert not p.evaluate("opLab.active")
    print("Passed 117 operations, full-throttle intervals, ground contact, phases, cameras and CSV")


def run():
    errors = []
    with sync_playwright() as pw:
        b = pw.chromium.launch(channel="chrome", args=["--no-sandbox", "--enable-unsafe-swiftshader"])
        p = b.new_page(viewport=dict(width=1280, height=760))
        p.set_default_timeout(15000)
        p.on("pageerror", lambda e: errors.append(str(e)[:200]))
        p.on(
            "request",
            lambda r: errors.append(r.url[:180]) if r.url.startswith(("https:", "http:")) else None,
        )
        verify_operations(p)
        verify_equipment(p)
        verify_atlas(p)
        assert not errors, errors
        b.close()
        b = pw.chromium.launch(channel="chrome", args=["--no-sandbox", "--disable-webgl"])
        p = b.new_page()
        p.goto((OUT / "mobility.html").as_uri() + "#zeong_ready_500")
        p.wait_for_function("window.atlas?.globe.mode==='flat'")
        assert p.locator("#map2").is_visible()
        b.close()
        print("All extra pages offline, 8 viewport sizes and no-WebGL fallback passed")


if __name__ == "__main__":
    run()
