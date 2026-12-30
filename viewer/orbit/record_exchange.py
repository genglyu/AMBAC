"""Record a reversible shoulder exchange using only the keys and free-look camera."""

import argparse
import json
import subprocess
from pathlib import Path

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera
from viewer.orbit.check_browser import start

FPS = 30
DURATION = 25
FRAMES = FPS * DURATION
PREVIEW = [
    0,
    2,
    3.5,
    4.1,
    4.6,
    5.0,
    5.6,
    6.7,
    7.5,
    8.5,
    9,
    10.5,
    12,
    13.8,
    15,
    17,
    18,
    19,
    20.35,
    21,
    22,
    23,
    24.9,
]
EXCHANGE = """
async frame=>{
  const f=window.flightTest,s=f.s,v=f.view,t=frame/30
  if(frame===0){
    window.lastPitch=window.lastYaw=0
    document.body.classList.add("play")
    s.press('look')
  }
  const ease=(a,b)=>{
    const u=Math.max(0,Math.min(1,(t-a)/(b-a)))
    return u*u*(3-2*u)
  }
  const yaw=2.31+2.09*ease(.45,4.15)+1.26*ease(4,7.3)-1.78*ease(8.5,13.5)+1.54*ease(14.5,18.6)-1.4*ease(19,24.4)
  const pitch=-.02+.11*ease(.7,4)-.24*ease(4.45,7.1)+.22*ease(8.8,13)+.15*ease(13,19)-.25*ease(19,24)
  v.zoom=.68+.14*ease(2,4.7)-.11*ease(7,10)+.13*ease(15,19)-.17*ease(21,24)
  s.gaze(0,-lastPitch)
  s.gaze(yaw-lastYaw,pitch)
  window.lastPitch=pitch
  window.lastYaw=yaw
  while(s.frames<4*frame) {
    if([420,1660].includes(s.frames)){s.press("weapon");s.release("weapon")}
    s.tick()
  }
  const c=s.pilot.chain
  const phase= s.frames<=420 ? "右肩扛炮　·　弹匣朝上，握把朝下" :
    c.change?(c.current===null?"右手离开挂点":c.change.next==='axe'?
      c.current==="launcher"?"T　收起火箭炮":"取下热能斧":
      c.current==="axe"?"T　挂回热能斧":"取回火箭炮"):
    c.current==='axe'?"右手持斧　·　火箭炮斜挂右后方":"回到右肩扛炮姿势"
  document.getElementById("showcase").textContent=phase
  s.notice=null
  f.step(0)
  await new Promise(requestAnimationFrame)
  return [s.frames,c.hand,!!c.change,s.pilot.impulse]
}
"""


def shoot(page, output, preview):
    page.evaluate("async()=>await flightTest.load('zaku')")
    page.add_style_tag(
        content="""
     #notice,.mission,#prompt,.tools,#modeBox,#hints,.status,.speed {display:none!important}
     #showcase {position:absolute;bottom:5.2%;left:50%;transform:translateX(-50%);
       font-size:clamp(17px,1.5vw,31px);letter-spacing:.08em;color:#fcfcff;white-space:nowrap;
       padding:.45em 1.1em;background:rgba(9,19,32,.83);border-left:.14em solid #ffbc63}
     .analysis {font-size:clamp(12px,1vw,19px)}
    """
    )
    page.evaluate("""()=>{const div=document.createElement("div")
                            div.id="showcase";document.body.appendChild(div)}""")
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    if preview:
        for t in PREVIEW:
            state = page.evaluate(EXCHANGE, round(FPS * t))
            print(t, *state)
            page.screenshot(path=output.with_name(f"still-{round(FPS * t):03d}.jpg"), quality=93)
    else:
        encoder = subprocess.Popen(
            [
                "ffmpeg",
                "-nostdin",
                "-loglevel",
                "error",
                "-y",
                "-f",
                "image2pipe",
                "-vcodec",
                "mjpeg",
                "-framerate",
                str(FPS),
                "-i",
                "pipe:0",
                "-an",
                "-threads",
                "6",
                "-c:v",
                "libx264",
                "-preset",
                "slow",
                "-crf",
                "16",
                "-vf",
                "scale=out_color_matrix=bt709:out_range=tv,format=yuv420p",
                "-color_primaries",
                "bt709",
                "-color_trc",
                "bt709",
                "-colorspace",
                "bt709",
                "-movflags",
                "+faststart",
                str(output),
            ],
            stdin=subprocess.PIPE,
        )
        try:
            for frame in range(FRAMES):
                state = page.evaluate(EXCHANGE, frame)
                if frame % 60 == 0:
                    print(*state, flush=True)
                encoder.stdin.write(page.screenshot(type="jpeg", quality=97))
        finally:
            encoder.stdin.close()
            assert encoder.wait() == 0
    assert not errors, errors
    assert state[1:3] == ["launcher", False]
    log = page.evaluate("()=>flightTest.s.report()")
    output.with_suffix(".json").write_text(json.dumps(log))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--preview", action="store_true")
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with sync_playwright() as pw:
        web = camera(pw)
        try:
            width = 768 if args.preview else 1920
            page = web.new_page(viewport=dict(width=width, height=width * 9 // 16))
            page.goto(args.input.resolve().as_uri())
            start(page, False)
            assert page.evaluate("typeof flightTest==='object'"), "Build with --test"
            shoot(page, args.output, args.preview)
        finally:
            web.close()


if __name__ == "__main__":
    main()
