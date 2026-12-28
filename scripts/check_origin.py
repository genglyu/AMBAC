"""Browser checks, including independent MuJoCo site-to-screen geometry tests."""

import argparse
import json
import sys
from http.server import ThreadingHTTPServer
from pathlib import Path
from threading import Thread

import mujoco as mj
import numpy as np
from playwright.sync_api import sync_playwright

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ambac.origin import Layout, dexterous
from ambac.origin_controls import DEST
from ambac.server import Handler
from ambac.soles import ANKLE_IDS, LIFT16, model
from ambac.verniers import Rig

ROOT = Path(__file__).resolve().parents[1]


def kinematics(page, mode, key):
    page.evaluate("x=>select(...x)", [mode, key])
    points = page.evaluate("""()=>view.record.frames.filter((_,i)=>i%23===0).map(f=>{
        const a=geometry(f);
        return {q:f.slice(1,24),ankles:f.slice(55,59),
           endpoints:[...a.arms.map(v=>v.c),...a.legs.map(v=>v.c)],jets:a.jets,plate:a.plate};
    })""")
    if mode in ("boost", "course"):
        m = model(pitch=page.evaluate("view.record.stats.pitch_deg??90"))
    else:
        m = dexterous(Layout(**page.evaluate("view.record.layout")))
    d = mj.MjData(m)
    sites = ["wrist_l", "wrist_r", "ankle_l", "ankle_r", "main_l", "main_r"]
    sites += ["plantar_l", "plantar_r"] if mode in ("boost", "course") else ["calf_l", "calf_r"]
    error = 0.0
    for pt in points:
        d.qpos[:7] = pt["q"][:7]
        d.qpos[3:7] /= np.linalg.norm(d.qpos[3:7])
        if mode in ("boost", "course"):
            d.qpos[7 + np.array(LIFT16)] = pt["q"][7:]
            d.qpos[7 + np.array(ANKLE_IDS)] = pt["ankles"]
        else:
            d.qpos[7:] = pt["q"][7:]
        mj.mj_forward(m, d)
        xy = [d.site(i).xpos.copy() for i in sites]
        error = max(
            error, float(np.max(np.abs(np.asarray(xy) - np.asarray(pt["endpoints"] + pt["jets"]))))
        )
        plate = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, "shield")
        if plate >= 0:
            error = max(error, float(np.max(np.abs(d.geom_xpos[plate] - pt["plate"]))))
    if error > 2.0e-5:
        raise AssertionError(f"Projected rig mismatch at {key} {error}")
    return error


def nozzles(page):
    """Validate local-to-world transforms, forces and torques of all valve banks."""
    records = page.evaluate("""()=>DB.omni.cases.map(id=>{
     const r=R[id];
     return [r.layout.collar,r.frames.filter((_,i)=>i%37===0).map(f=>{
         let p=geometry(f,r.layout);
         return {q:f.slice(1,24),ankles:f.slice(55,59),jets:p.jets,axes:p.axes,vals:f.slice(63,89),
                 measured:f.slice(89,95),force:p.sum,torque:p.jets.reduce((t,x,i)=>add(t,cross(sub(x,p.com),p.force[i])),[0,0,0])};
     })]
    })""")
    rigs = [Rig(), Rig(collar=True)]
    errors = np.zeros(4)
    checked = 0
    for collar, samples in records:
        rig = rigs[int(collar)]
        d = rig.d
        for a in samples:
            d.qpos[:7] = a["q"][:7]
            d.qpos[3:7] /= np.linalg.norm(d.qpos[3:7])
            d.qpos[7 + np.array(LIFT16)] = a["q"][7:]
            d.qpos[7 + np.array(ANKLE_IDS)] = a["ankles"]
            mj.mj_fwdPosition(rig.m, d)
            actual = np.r_[a["force"], a["torque"]] * 0.001
            err = [
                np.max(abs(d.site_xpos[rig.bank.sites] - a["jets"])),
                np.max(abs(rig.bank.axes(d) - a["axes"])),
                np.max(abs(actual[:3] - a["measured"][:3])),
                np.max(abs(actual[3:] - a["measured"][3:])),
            ]
            errors = np.maximum(errors, err)
            checked += 1
    assert np.all(errors < [3e-5, 1.0e-5, 2.0e-5, 1.0e-4]), errors
    return dict(samples=checked, errors=errors.tolist())


def run(pics):
    errors = []
    summary = {}
    with sync_playwright() as p:
        browser = p.chromium.launch(
            channel="chrome", args=["--no-sandbox", "--enable-unsafe-swiftshader"]
        )
        page = browser.new_page(viewport={"width": 1440, "height": 930}, accept_downloads=True)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto((DEST / "index.html").as_uri())
        page.wait_for_selector("#heading")
        if pics:
            page.screenshot(path=DEST / "preview.png")
        assert page.evaluate("view.id==='omni_sweep'&&view.mesh==='skin'")
        summary["vernier"] = nozzles(page)
        assert page.locator("#bestJet").get_attribute("data-value") == "clear"
        assert page.locator("#unknownJet").get_attribute("data-value") == "rapid"
        assert page.locator("#lossJet").get_attribute("data-value") == "moment"
        page.locator("#jetLength").fill("3")
        assert page.locator("#unknownJet").get_attribute("data-value") == "clear"
        page.locator("#jetLength").fill("20")
        page.locator("#lossJet").click()
        assert page.locator("#jetPose").input_value() == "moment"
        page.locator("#unknownJet").click()
        page.locator("#jetMount").select_option("no_left")
        assert "0.27" in page.locator("#jetValues").inner_text()
        page.locator("#jetMount").select_option("no_right")
        assert "1.66" in page.locator("#jetValues").inner_text()
        page.locator("#jetMount").select_option("arm")
        with page.expect_download() as dl:
            page.locator("#export").click()
        lines = dl.value.path().read_text().splitlines()
        assert len(lines) > 400 and all(len(r.split(",")) == 97 for r in lines)
        assert "side_l_kN" in lines[0]
        page.locator("#jetPose").select_option("home")
        assert "0.27" in page.locator("#jetValues").inner_text()
        page.locator("#jetType").select_option("moment")
        page.locator("#jetCardinal [data-axis='0,90']").click()
        assert page.evaluate("jetMap.el===90&&jetMap.torque")
        page.locator("#jetMount").select_option("collar")
        page.locator("#jetType").select_option("force")
        page.locator("#jetField").click()
        assert page.evaluate("Math.abs(jetMap.el)<10&&Math.abs(jetMap.az)<15")
        page.locator("#bestJet").click()
        page.locator("#jetMount").select_option("arm")
        page.locator("#jetPose").select_option("standby")
        if pics:
            page.locator("#extra article").nth(1).screenshot(path=DEST / "omni" / "map.png")
        assert page.locator("#pairPose").input_value() == "mixed"
        assert "1.424 kN" in page.locator("#pairResults").inner_text()
        page.locator("#pairM").fill("5")
        assert "1.112 kN" in page.locator("#pairResults").inner_text()
        assert "0.768 kN" in page.locator("#pairResults").inner_text()
        if pics:
            page.locator("#extra article").nth(2).screenshot(path=DEST / "omni" / "joint.png")
        page.locator("#pairPose").select_option("rapid")
        page.locator("#pairM").fill("9")
        assert page.locator("#pairResults").inner_text().count("力矩不足") == 4
        page.locator("#pairChart").click()
        assert 4 < float(page.locator("#pairM").input_value()) < 5
        page.locator('[data-open="omni_binary"]').first.click()
        assert not page.evaluate("view.record.stats.arrived")
        page.locator('[data-open="omni_quiet"]').first.click()
        assert page.evaluate("view.record.stats.arrived")
        assert page.evaluate("Math.abs(view.record.stats.bit_ms-5)<1e-9")
        page.evaluate("seek(view.end)")
        assert page.locator("#phase").inner_text() == "断控检查"
        page.evaluate("select('omni','omni_reverse')")
        assert page.locator("#omniSegments button").count() == 5
        assert "180°" in page.locator("#summary").inner_text()
        page.locator("#omniSegments button").nth(2).click()
        assert page.locator("#phase").inner_text() == "转向回环 2 / 2"
        page.locator("#omniSegments button").nth(3).click()
        assert page.evaluate("view.current[87]===1&&view.current[88]===0&&view.current[90]>1.65")
        page.evaluate("select('omni','omni_curve')")
        assert page.locator("#omniSegments button").count() == 7
        assert page.locator("#curvePath").is_visible()
        assert "1.644 m" in page.locator("#summary").inner_text()
        assert "53.1%" in page.locator("#extra article").last.inner_text()
        if pics:
            page.locator("#extra article").first.screenshot(path=DEST / "omni" / "curve.png")
        page.locator("#curvePath").click(position={"x": 130, "y": 120})
        assert page.evaluate("view.manual&&view.time>=0&&view.time<=view.record.stats.route_s")
        page.locator("#omniSegments button").nth(2).click()
        assert page.locator("#phase").inner_text() == "连续换向 3 / 5"
        page.locator('[data-metric="pathErr"]').click()
        assert page.evaluate("view.chart.top>1.8&&view.chart.top<=2.5")
        page.locator('[data-metric="pathAngle"]').click()
        assert page.evaluate("view.chart.top>50&&view.chart.top<=80")
        with page.expect_download() as dl:
            page.locator("#export").click()
        lines = dl.value.path().read_text().splitlines()
        assert len(lines) > 1500 and all(len(line.split(",")) == 113 for line in lines)
        assert lines[0].endswith("ref_error_m,ref_error_deg,arc_m")
        assert 1.643 < float(lines[-1].split(",")[-1]) < 1.645
        page.locator("[data-mode=course]").click()
        assert page.evaluate("view.id==='tank_adapt'&&view.mesh==='skin'")
        page.locator("#mesh").click()
        assert page.evaluate("view.mesh==='shells'")
        if pics:
            page.screenshot(path=DEST / "course" / "shells.png")
        page.locator("#mesh").click()
        assert page.evaluate("view.mesh==='rods'")
        page.locator('[data-stage="4"] [data-at]').click()
        assert page.locator("#phase").inner_text() == "第二次换向"
        page.locator('[data-metric="mass"]').click()
        assert page.evaluate("view.chart.low>59")
        with page.expect_download() as dl:
            page.locator("#export").click()
        lines = dl.value.path().read_text().splitlines()
        assert len(lines) > 1800 and all(len(line.split(",")) == 63 for line in lines)
        assert 59527 < float(lines[-1].split(",")[-1]) < 59528
        page.locator('[data-mode="feedback"]').click()
        assert page.evaluate("view.metric==='residual' && view.record.stats.arrived")
        assert page.locator(".feedbackTable td[data-open]").count() == 27
        page.locator('[data-at="4.32"]').click()
        assert page.locator("#phase").inner_text() == "断控漂浮"
        page.locator('[data-open="blind_heavy_80_800"]').click()
        assert not page.evaluate("view.record.stats.arrived")
        page.locator('[data-open="track_heavy_80_800_diag3"]').click()
        if pics:
            page.locator("#mesh").click()
            page.screenshot(path=DEST / "tracking" / "preview.png", full_page=True)
            page.locator("#mesh").click()
            page.locator("#mesh").click()
        with page.expect_download() as dl:
            page.locator("#export").click()
        lines = dl.value.path().read_text().splitlines()
        assert all(len(x.split(",")) == 60 for x in lines)
        assert float(lines[-1].split(",")[-1]) < 0.001
        page.locator('[data-key$="_avg"]').click()
        assert page.evaluate("view.record.stats.average && !view.record.stats.arrived")
        summary["feedback_angle_deg"] = page.evaluate("view.record.stats.hold_error_deg")
        page.locator("#makeTracking").click()
        page.locator('[name="controller"]').select_option("blind")
        assert page.locator("[name=offset_deg]").is_disabled()
        assert "--blind --html" in page.locator("#trackCommand").inner_text()
        page.keyboard.press("Escape")
        page.locator("[data-mode=switch]").click()
        assert page.evaluate("view.id") == "edit_diag_3_35"
        assert page.locator("#editGrid td[data-open]").count() == 120
        page.locator("#editJump").click()
        assert page.evaluate("Math.abs(view.time-1.12)<.000001")
        page.locator("[data-column=room]").click()
        page.locator("#editGrid [data-open=edit_x_12_90]").click()
        assert page.evaluate("view.id") == "edit_x_12_90"
        assert page.evaluate("view.record.stats.propellant_kg") == 0
        page.locator("#makeSwitch").click()
        assert "--switch 0.9" in page.locator("#switchCommand").inner_text()
        page.keyboard.press("Escape")
        page.locator("#editAngle").select_option("6")
        assert page.evaluate("view.id") == "edit_x_6_90"
        page.locator("#mesh").click()
        page.evaluate("select('switch','edit_diag_6_35_95')")
        if pics:
            page.screenshot(path=DEST / "retarget" / "preview.png")
        page.locator("#mesh").click()
        page.locator("#mesh").click()
        summary["max_mount_error_m"] = max(
            kinematics(page, mode, key)
            for mode, key in [
                ("course", "tank_adapt"),
                ("course", "route_fast"),
                ("boost", "full90"),
                ("boost", "free30"),
                ("turn", "early"),
                ("turn", "back"),
                ("turn", "yaw180_power"),
                ("feedback", "track_heavy_80_800_diag3"),
            ]
        )
        summary["views"] = page.evaluate("""()=>{
           let n=0;
           for(const [mode,ids] of Object.entries(sets)){
               for(let id of ids){
                  select(mode,id,false);
                  for(const x of [.0,.34,.85,1.]){
                    seek(view.end*x);
                    if(!view.current.every(Number.isFinite))throw Error('Bad state '+id);
                  }
                  n++;
               }
           }
           return n;
        }""")
        page.locator("#mesh").click()
        page.evaluate("select('drop','brake')")
        if pics:
            page.screenshot(path=DEST / "release" / "preview.png")
        page.locator("#delay").fill("3")
        assert "-10 ms" in page.locator("#delayVal").inner_text()
        page.locator("#massDelta").fill("4")
        assert "+600 kg" in page.locator("#massDeltaVal").inner_text()
        page.locator("#rack [data-mode=chain]").click()
        page.locator('td[data-open="early_z-"]').click()
        assert page.evaluate("view.id") == "early_z-"
        page.locator("#rack [data-mode=turn]").click()
        page.locator('[data-weights="0,0,1"]').click()
        assert "协同" in page.locator("#recommend").inner_text()
        assert page.locator("#singleMatrix td[data-open]").count() == 20
        assert page.locator("#singleMatrix .matrix").evaluate("e=>e.scrollWidth<=e.clientWidth+1")
        page.locator("#singleMatrix [data-open=solo_right_arm_mixed]").click()
        assert page.evaluate("view.metric==='single' && view.record.stats.cycles===15")
        assert page.evaluate("view.chart.labels[2]==='屈肘'")
        page.locator("#singleMatrix [data-at]").first.click()
        assert page.evaluate("Math.abs(view.time*15-view.cut)<1.e-6")
        page.locator("#singleMatrix [data-open=solo_left_leg_diag_3]").click()
        assert page.evaluate("view.chart.labels[2]==='屈膝'")
        if pics:
            page.screenshot(path=DEST / "limb" / "preview.png", full_page=True)
        page.locator("#plan").click()
        assert "--goal" in page.locator("#command").inner_text()
        page.keyboard.press("Escape")
        page.locator("#rack [data-mode=boost]").click()
        page.locator("#dv").fill("8")
        page.locator('[data-warm="1"]').click()
        assert "8.0 m/s" in page.locator("#dvValue").inner_text()
        page.locator("#play").click()
        page.wait_for_timeout(200)
        page.locator("#play").click()
        assert 0.0 < page.evaluate("view.time") < 1.5
        with page.expect_download() as dl:
            page.locator("#export").click()
        csv = dl.value.path().read_text().splitlines()
        assert len(csv) > 100 and all(len(line.split(",")) == 59 for line in csv)
        for width, height in [(1920, 1080), (1100, 750), (820, 1024), (390, 850), (340, 720)]:
            page.set_viewport_size({"width": width, "height": height})
            for mode, key in [
                ("omni", "omni_sweep"),
                ("omni", "omni_blind"),
                ("omni", "omni_reverse"),
                ("omni", "omni_curve"),
                ("course", "tank_adapt"),
                ("switch", "edit_x_12_90"),
                ("feedback", "track_heavy_80_800_diag3"),
                ("turn", "balanced"),
                ("turn", "solo_right_arm_mixed"),
                ("chain", "orbit"),
                ("chain", "closed_x+"),
                ("drop", "correct"),
                ("boost", "full90"),
            ]:
                page.evaluate("p=>select(...p)", [mode, key])
                if key == "omni_reverse":
                    page.locator(".jetMore").evaluate("e=>e.open=true")
                assert page.evaluate("document.body.scrollWidth<=innerWidth+1"), (width, mode, key)
        page.set_viewport_size({"width": 1280, "height": 850})
        with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                page.goto("http://127.0.0.1:" + str(server.server_port) + "/results/origin/index.html")
                page.locator("#jetPose").select_option("rapid")
                page.locator("#jetMount").select_option("collar")
                page.locator("#jetAz").fill("135")
                page.locator("#jetEl").fill("-17")
                page.locator("#jetLength").fill("16")
                page.locator("#econJet").check()
                page.locator("#solveJet").click()
                page.wait_for_function("view.id.startsWith('drive_')", timeout=20000)
                stats = page.evaluate("view.record.stats")
                assert stats["arrived"] and stats["mount"] == "collar" and stats["weights"]["fuel"] == 1
                assert abs(np.linalg.norm(stats["target_m"]) - 0.16) < 1.0e-8
                summary["custom_translation_m"] = stats["hold_position_m"]
                page.locator("#jetMount").select_option("arm")
                page.locator("#jetControl").select_option("coast")
                page.locator("#halfJet").click()
                page.locator("#econJet").uncheck()
                assert "--goal 180 0 0" in page.locator("#cmdJet").inner_text()
                page.locator("#jetGoal1").fill("181")
                assert page.locator("#copyJet").is_disabled()
                page.locator("#jetGoal1").fill("0")
                page.locator("#solveJet").click()
                page.wait_for_function("view.record.stats.cycles===2", timeout=60000)
                summary["custom_half_deg"] = page.evaluate("view.record.stats.hold_error_deg")
                assert summary["custom_half_deg"] < 0.001
                page.locator("#jetControl").select_option("after")
                assert "--after" in page.locator("#cmdJet").inner_text()
                page.locator("#jetControl").select_option("servo")
                page.locator("#jetPose").select_option("mixed")
                page.locator("#jetMount").select_option("no_left")
                for j, value in enumerate([1.7, -2.1, 3.3]):
                    page.locator(f"#jetGoal{j}").fill(str(value))
                assert "--servo" in page.locator("#cmdJet").inner_text()
                if pics:
                    page.locator(".jetMore").screenshot(path=DEST / "omni" / "custom.png")
                page.locator("#solveJet").click()
                page.wait_for_function(
                    "view.id.startsWith('drive_')&&view.record.stats.kind==='feedback'", timeout=60000
                )
                summary["custom_servo_m"] = page.evaluate("view.record.stats.hold_position_m")
                assert summary["custom_servo_m"] < 1e-4
                assert page.evaluate("view.record.frames.every(f=>f[87]===0&&f[95]===-2)")
                assert page.evaluate("view.record.stats.arrived&&view.record.stats.prep_s>3")
                page.locator("#plan").click()
                page.locator("button[type=submit]").click()
                page.wait_for_function("view.id.startsWith('live_')", timeout=60000)
                summary["local_hold_error_deg"] = page.evaluate("view.record.stats.hold_error_deg")
                assert summary["local_hold_error_deg"] < 0.001
                page.locator("[data-mode=switch]").click()
                page.locator("#makeSwitch").click()
                page.locator("input[name=axis0]").fill("-1")
                page.locator("input[name=axis1]").fill("4")
                page.locator("input[name=angle]").fill("5.5")
                page.locator("input[name=switch]").fill("47")
                page.locator("#editForm button[type=submit]").click()
                page.wait_for_function("view.id.startsWith('redirect_')", timeout=60000)
                summary["custom_switch_deg"] = page.evaluate("view.record.stats.hold_error_deg")
                assert summary["custom_switch_deg"] < 0.001
                page.locator("[data-mode=feedback]").click()
                page.locator("#makeTracking").click()
                for k, v in dict(
                    shield=3850, delay_ms=120, extra_ms=640, offset_deg=2, seed=2314, noise_deg=0.002
                ).items():
                    page.locator(f"#feedbackForm input[name={k}]").fill(str(v))
                page.locator("#feedbackForm [name=axis]").select_option("y")
                page.locator("#feedbackForm [name=controller]").select_option("avg")
                assert "--shield 3850" in page.locator("#trackCommand").inner_text()
                page.locator("#feedbackForm button[type=submit]").click()
                page.wait_for_function("view.id.startsWith('observed_')", timeout=20000)
                assert page.evaluate("view.record.stats.shield_kg===3850 && view.cut===4.16")
                summary["loaded_deg"] = page.evaluate("view.record.stats.hold_error_deg")
                assert 0.001 < summary["loaded_deg"] < 0.002
                assert page.locator(".feedbackTable td[data-open]").count() == 27
                for path, kind in (
                    ("report.html", "text/html"),
                    ("AMBAC-flight.pdf", "application/pdf"),
                    ("AMBAC-flight.mp4", "video/mp4"),
                    ("AMBAC-omni.mp4", "video/mp4"),
                    ("AMBAC-reversal.mp4", "video/mp4"),
                    ("omni/policy.csv", "text/csv"),
                    ("retarget/verified.csv", "text/csv"),
                ):
                    response = page.request.get(
                        f"http://127.0.0.1:{server.server_port}/results/origin/{path}"
                    )
                    assert response.ok and response.headers["content-type"].startswith(kind)
            finally:
                server.shutdown()
                thread.join()
        browser.close()
    if errors:
        raise AssertionError(errors[:5])
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pictures", action="store_true")
    run(parser.parse_args().pictures)
