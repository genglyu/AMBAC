"""Validate the browser's decoded frames against the 427 original simulations."""

import numpy as np
from playwright.sync_api import sync_playwright

if __package__:
    from .twin_playback import FORMS, PROFILES, profile_sources, sources
else:
    from twin_playback import FORMS, PROFILES, profile_sources, sources


def check(page, fitted):
    root = PROFILES if fitted else FORMS
    cases = profile_sources() if fitted else sources()
    path = PROFILES.parent / ("profiles.html" if fitted else "forms.html")
    page.goto(path.as_uri() + "#play/oggo/depart/blocks")
    page.wait_for_function("!!window.formLab?.view?.unit")
    assert page.locator(".fp-open").count() == (5 if fitted else 7)
    rows = []
    for k, mode, _, record in cases:
        with np.load(root / (record + ".npz")) as z:
            t = z["t"][-1]
            power = z["integrals"][-1]
            speed = np.linalg.norm(z["velocity"][-1])
            stamp = 24.2 if mode == "depart" else 0.5 * (t - 2)
            idx = round(stamp / z["t"][1])
            stamp = float(z["t"][idx])
            u = z["u"][idx]
            q = z["qpos"][idx]
        rows.append(
            [
                k,
                mode,
                record.split("/")[-1],
                t,
                power[9] / (220 * 9.80665),
                power[7] / 1000,
                speed,
                stamp,
                u.sum() / 1000,
                q[7:].tolist(),
            ]
        )
    assert len(rows) == (379 if fitted else 48)
    for start in range(0, len(rows), 18):
        failures = page.evaluate(
            """rows=>{
          const lab=formLab, failures=[], near=(a,b)=>Number.isFinite(a)&&Math.abs(a-b)<.00002+Math.abs(b)*2e-6;
          for(const [k,m,id,t,fuel,work,v,stamp,power,q] of rows){
            lab.start(k,m,id,'blocks'); lab.seek(t);
            const end=lab.state;
            if(end.id!==id||!near(end.duration,t)||!near(end.fuel,fuel)||!near(end.work,work)||!near(end.speed,v)||end.main+end.rcs!==0){failures.push([id,'end',end]);continue}
            if(m==='slew' && !(end.remaining<.001)) failures.push([id,'angle',end.remaining]);
            if(m==='depart'||m==='slew'){
              lab.seek(stamp);const s=lab.state;
              if(!near(s.main+s.rcs,power))failures.push([id,'level',s.main+s.rcs,power]);
              for(const [j,[node,axis]] of lab.view.unit.joints.entries())if(Math.abs(node.quaternion.w-Math.cos(q[j]/2))>2.e-5)failures.push([id,'hinge',j]);
            }
          }
          return failures
        }""",
            rows[start : start + 18],
        )
        assert not failures, failures[:4]
    for k in dict.fromkeys(r[0] for r in rows):
        page.evaluate("k=>{formLab.start(k,'depart','','paint'); formLab.seek(17.20)}", k)
        page.click("[data-view=iso]")
        before = page.evaluate(
            "[formLab.state.id,formLab.state.t,formLab.view.az,formLab.view.alt,formLab.view.zoom]"
        )
        shots = []
        for m in ("paint", "blocks"):
            page.click("#fpLooks [data-look=" + m + "]")
            after = page.evaluate(
                "[formLab.state.id,formLab.state.t,formLab.view.az,formLab.view.alt,formLab.view.zoom]"
            )
            assert after == before
            assert page.evaluate("formLab.view.renderer.info.render.triangles") > 100
            shots.append(page.locator("#formPlayer canvas").screenshot())
        assert shots[0] != shots[1]
    if fitted:
        page.evaluate("formLab.start('rx78','ambac','rx78_ambac_04_100_100_6')")
        page.select_option("#fpBody", "oggo")
        page.select_option("#fpTask", "rcs")
        assert page.evaluate("formLab.state.id") == "oggo_rcs_04_100_100_6"
        page.evaluate("formLab.start('rx78','slew','rx78_slew_half_rcs');formLab.seek(0)")
        assert abs(page.evaluate("formLab.state.remaining") - 180) < 1.0e-4
        page.select_option("#fpBody", "oggo")
        assert page.evaluate("formLab.state.id") == "oggo_slew_half_rcs"
    for w, h in ((1360, 780), (890, 740), (640, 730), (390, 840), (320, 650)):
        page.set_viewport_size(dict(width=w, height=h))
        page.wait_for_timeout(100)
        issue = page.evaluate("""()=>{const box=document.querySelector('#formPlayer');
        return [box.scrollWidth-box.clientWidth,box.getBoundingClientRect().right-innerWidth]}""")
        assert max(issue) <= 1, (w, h, issue)
    page.set_viewport_size(dict(width=1200, height=810))
    page.keyboard.press("Escape")
    assert not page.locator("dialog").is_visible()
    for button in page.locator("button.fp-open").all():
        button.click()
        assert page.locator("#formPlayer").is_visible()
        page.click("#fpClose")
    print(
        path.name,
        len(rows),
        "simulations, display layers, camera, controls and telemetry passed",
        flush=True,
    )


def run():
    errors = []
    with sync_playwright() as pw:
        b = pw.chromium.launch(channel="chrome", args=["--no-sandbox", "--enable-unsafe-swiftshader"])
        p = b.new_page(viewport=dict(width=1280, height=810))
        p.set_default_timeout(30000)
        p.on("pageerror", lambda e: errors.append(str(e)[:220]))
        p.on(
            "request",
            lambda r: errors.append(r.url[:120]) if r.url.startswith(("https:", "http:")) else None,
        )
        for fit in (True, False):
            check(p, fit)
        p.goto((PROFILES.parent / "report.html").as_uri())
        assert p.locator("article").count() == 39
        p.locator("#mounts .fp-open").click()
        assert p.evaluate("formLab.state.key") == "ball"
        b.close()
        b = pw.chromium.launch(channel="chrome", args=["--no-sandbox", "--disable-webgl"])
        p = b.new_page()
        p.goto((PROFILES.parent / "profiles.html").as_uri() + "#play/zaku/depart/blocks")
        p.wait_for_selector("#fpError")
        assert p.evaluate("()=>{formLab.seek(25.2);return formLab.state.speed}") > 70
        b.close()
    assert not errors, errors
    print("Offline playback and WebGL fallback passed")


if __name__ == "__main__":
    run()
