"""Check touch input and synthetic orientation events. Requires a --test build."""

import argparse
import json
from pathlib import Path

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera

MOCK = """
window.permissions=0; window.decision='denied';window.active=new Set();
Object.defineProperty(window,'DeviceOrientationEvent',{value:class{},configurable:true});
DeviceOrientationEvent.requestPermission=async()=>{window.permissions++;return window.decision}
const add=window.addEventListener.bind(window), remove=window.removeEventListener.bind(window);
window.addEventListener=(k,cb,...opts)=>{
  if(k==='deviceorientation'){active.add(cb);return}
  add(k,cb,...opts)
}
window.removeEventListener=(k,cb,...opts)=>{
  if(k==='deviceorientation'){active.delete(cb);return}
  remove(k,cb,...opts)
}
window.emit=(alpha,beta=90,gamma=0)=>{for(const cb of active)cb({alpha,beta,gamma})}
"""
HIT_TEST = """()=>{
 const buttons=[...document.querySelectorAll('#mobile button')].filter(b=>b.offsetWidth>0)
 return buttons.filter(b=>{
    const a=b.getBoundingClientRect()
    return document.elementFromPoint(a.left+a.width*.5,a.top+a.height*.5)!==b
 }).map(e=>e.textContent)
}"""


def run(browser, url, folder):
    page = browser.new_page(
        viewport={"width": 390, "height": 844}, is_mobile=True, has_touch=True, device_scale_factor=1
    )
    errors = []
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.add_init_script(MOCK)
    page.goto(url)
    page.wait_for_function("window.flightTest?.ready", timeout=50000)
    page.tap("#play")
    assert page.evaluate("!permissions && !active.size")
    page.tap("#motionToggle")
    assert page.evaluate("permissions===1 && !active.size")
    page.evaluate("window.decision='granted'")
    page.tap("#motionToggle")
    page.wait_for_function("active.size===1")
    page.evaluate("emit(0)")
    page.wait_for_selector("#motionZero", state="visible")
    assert not page.evaluate(HIT_TEST)
    page.evaluate("emit(20)")
    page.wait_for_function("flightTest.s.changes.length>2", timeout=5000)
    page.tap("#motionZero")
    page.tap("#pause")
    page.wait_for_function("active.size===0")
    page.tap("#settings")
    page.select_option("#motionMode", "tilt")
    page.tap("#close")
    if not page.evaluate("flightTest.run"):
        page.tap("#play")
    page.wait_for_function("active.size===1")
    page.set_viewport_size({"width": 844, "height": 390})
    page.evaluate("window.dispatchEvent(new Event('orientationchange'));emit(null,60)")
    page.wait_for_selector("#motionZero", state="visible")
    page.evaluate("window.count=flightTest.s.changes.length;emit(null,78)")
    page.wait_for_function("flightTest.s.changes.length>count")
    assert not page.evaluate(HIT_TEST)
    page.tap("#motionToggle")
    assert page.evaluate("!active.size && permissions===2")
    page.tap("#mobileTrim")
    page.wait_for_function("flightTest.s.preparing || flightTest.s.preparations.length")
    if page.evaluate("flightTest.s.preparing"):
        page.tap("#mobileTrim")
    page.wait_for_function("!flightTest.s.preparing")
    # Hold W across real rendering frames. A tap could begin and end in
    # the same frame and never reach an actuator.
    button = page.locator('#mobile [data-step="forward"]').bounding_box()
    point = {"x": button["x"] + button["width"] / 2, "y": button["y"] + button["height"] / 2}
    events = page.context.new_cdp_session(page)
    events.send("Input.dispatchTouchEvent", {"type": "touchStart", "touchPoints": [point]})
    page.wait_for_function("flightTest.s.pressed.has('forward')")
    page.evaluate("window.startFrame=flightTest.s.frames")
    page.wait_for_function("flightTest.s.frames>startFrame+12")
    events.send("Input.dispatchTouchEvent", {"type": "touchEnd", "touchPoints": []})
    page.wait_for_function("!flightTest.s.pressed.has('forward')")
    page.tap("#pause")
    result = page.evaluate("flightTest.s.report()")
    assert result["preparations"] and result["release_events"]
    assert not any(
        x in json.dumps(result["events"]) for x in ("alpha", "beta", "gamma", "deviceorientation")
    )
    assert not errors, errors
    folder.mkdir(exist_ok=True, parents=True)
    (folder / "mobile.json").write_text(json.dumps(result, ensure_ascii=False) + "\n")
    print(
        result["vehicle"],
        result["ticks"],
        len(result["events"]),
        "events, touch and synthetic orientation passed",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("preview")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    url = (
        args.preview
        if args.preview.startswith("http://127.0.0.1:")
        else Path(args.preview).resolve().as_uri()
    )
    with sync_playwright() as pw:
        browser = camera(pw)
        try:
            run(browser, url, args.output)
        finally:
            browser.close()


if __name__ == "__main__":
    main()
