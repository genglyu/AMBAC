"""Exercise local-only, static annotated models, including their common-scale plate."""

import argparse
from pathlib import Path

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
VIS = ROOT / "assets/public-models"
KEYS = ("rx78", "zaku", "ball", "zeong", "oggo")


def run(preview):
    errors = []
    with sync_playwright() as pw:
        b = pw.chromium.launch(channel="chrome", args=["--no-sandbox", "--enable-unsafe-swiftshader"])
        p = b.new_page(viewport=dict(width=1550, height=860))
        p.set_default_timeout(14000)
        p.on("pageerror", lambda e: errors.append(str(e)[:185]))
        p.on(
            "request",
            lambda r: errors.append(r.url[:120]) if r.url.startswith(("https:", "http:")) else None,
        )
        p.goto((VIS / "index.html").as_uri() + "#compare")
        p.wait_for_selector("#lineup[data-ready=yes]")
        for face in ("front", "side", "aft"):
            p.click("[data-face=" + face + "]")
            shots = []
            for layer in ("visual", "physics"):
                p.click("[data-row=" + layer + "]")
                p.wait_for_function(
                    '([face,layer])=>document.querySelector("[data-face="+face+"]").ariaPressed==="true"&&document.querySelector("[data-row="+layer+"]").ariaPressed==="true"',
                    arg=[face, layer],
                )
                # Count solid pixels in every bay so a missing hidden clone cannot pass.
                counts = p.evaluate("""()=>{
                  const source=document.querySelector('#rank'), probe=document.createElement('canvas');
                  probe.width=1040;probe.height=260;
                  const c=probe.getContext('2d');c.drawImage(source,0,0,1040,260);
                  return Array.from({length:5},(_,i)=>c.getImageData(61+196*i,0,178,260).data.filter((v,index)=>index%4===3&&v>200).length)
                }""")
                assert min(counts) > 800, (face, layer, counts)
                file = (
                    VIS / ("preview.png" if layer == "visual" else "mechanical.png")
                    if preview and face == "front"
                    else None
                )
                shots.append(p.locator("#lineSheet").screenshot(path=file))
            assert shots[0] != shots[1]
        p.keyboard.press("Escape")
        for key in KEYS:
            p.click("[data-body=" + key + "]")
            p.wait_for_function("k=>staticLab.state.ready && staticLab.state.key===k", arg=key)
            p.click("[data-camera=front]")
            base = p.evaluate("staticLab.state")
            shots = set()
            for mode, active in [
                ("physics", [False, True]),
                ("over", [True, True]),
                ("visual", [True, False]),
            ]:
                p.click("[data-layer=" + mode + "]")
                state = p.evaluate("staticLab.state")
                assert (
                    state["visible"] == active
                    and state["eye"] == base["eye"]
                    and state["zoom"] == base["zoom"]
                )
                shots.add(p.locator("#plot canvas").screenshot())
            assert len(shots) == 3
            for pick in ("ports", "hinges"):
                p.check("#" + pick)
                assert p.locator("#plot canvas").screenshot() not in shots
                p.uncheck("#" + pick)
            for tag in ("glb", "urdf", "rig", "phys", "run", "details", "points", "specList"):
                rel = p.locator("#" + tag).get_attribute("href").split("#")[0]
                assert (VIS / rel).is_file(), (key, rel)
            for option in p.locator("#chooseRig option").evaluate_all("o=>o.map(s=>s.value)"):
                p.select_option("#chooseRig", option)
                p.wait_for_function(
                    "k=>staticLab.state.ready && staticLab.state.rigMode===k", arg=option
                )
                assert (VIS / p.locator("#phys").get_attribute("href")).is_file()
                assert (VIS / p.locator("#run").get_attribute("href").split("#")[0]).is_file()
                assert p.locator("#summary [data-match]").count() == 1
                if option.startswith("mount_"):
                    assert key + "_" + option[6:] + "/" in p.locator("#phys").get_attribute("href")
            if key == "ball":
                for choice, extent, path in (
                    ("source", "18.96", "study/ball/"),
                    ("drawing", "14.83", "study/ball_aligned/"),
                ):
                    p.select_option("#selectBall", choice)
                    p.wait_for_function("()=>staticLab.state.ready")
                    assert extent in p.locator("#dimensions").text_content()
                    assert path in p.locator("#glb").get_attribute("href")
                    assert (VIS / p.locator("#urdf").get_attribute("href")).is_file()
            if key == "oggo":
                p.select_option("#selectFit", "uniform")
                assert "7.22" in p.locator("#dimensions").text_content()
                p.select_option("#selectFit", "nominal")
                assert "7.80" in p.locator("#dimensions").text_content()
            print(key, "layers, dimensions, pivots and links passed", flush=True)
        for w, h in [(1280, 720), (925, 800), (750, 810), (414, 900), (390, 800), (320, 660)]:
            p.set_viewport_size(dict(width=w, height=h))
            p.wait_for_timeout(80)
            assert p.evaluate("document.documentElement.scrollWidth<=innerWidth+1"), w
            p.click("#together")
            assert p.locator("#closeRow").is_visible()
            p.click("#closeRow")
        assert not errors, errors
        b.close()
        print("Local-only static viewer passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", action="store_true")
    run(parser.parse_args().preview)
