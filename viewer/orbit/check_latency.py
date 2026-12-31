"""Time the browser pilot in isolation and sample animation intervals separately."""

import argparse
import json
from math import ceil
from pathlib import Path
from statistics import mean

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera

from .check_browser import start
from .qualify import FLEET, sha

CASES = ("manual", "chord", "grid", "off_axis", "sweep", "release", "stop", "park")
RUN = """
([mode, axis]) => {
  const s = flightTest.s
  if (flightTest.run) throw Error('Expected paused renderer')
  const trial = mode === 'grid' || mode === 'off_axis'
  if (mode === 'grid') s.reset(true, false, 21, 30, 18)
  else if (mode === 'off_axis') s.reset(true, false, axis, 75, 60)
  else s.reset()
  const n = 720
  const times = [], p = s.pilot
  if(mode==='stop') {
    s.press('boost')
    s.press('left')
    while(s.frames<1800 && p.velocity.length()<0.39)s.tick()
    if(p.velocity.length()<0.39||p.velocity.length()>=1)throw Error('Invalid braking onset')
  }
  if(mode==='park') {
    s.press('boost')
    s.press('left')
    for(let i=0;i<510;i++) s.tick()
  }
  const start = s.frames
  let first = null
  for(let i=0; i<n; i++){
    const t = performance.now()
    if (!trial) {
      if((mode==='stop'||mode==='park') && i===0){
        s.release('left')
        s.release('boost')
        if(mode==='park'){
          s.press('park')
          s.release('park')
        }
      }
      if(mode==='manual' && i===0) s.gaze(-0.42, 0.25)
      if(mode==='sweep' && i<102 && i%2===0) s.gaze(-85*Math.PI/(180*51),0)
      if(mode==='release'){
        if(i===0) for(const p of s.flights)p.velocity.set(3,2,-1)
        if(i===0)s.press('rollRight')
        if(i===380)s.release('rollRight')
      }
      if(mode==='chord'){
        if(i===0) for(const key of ['boost','forward','left','up']) s.press(key)
        if(i===180) s.press('rollRight')
        if(i>300 && i<=360) s.gaze(0.004, -0.002)
        if(i===480) {
          for (const key of ['boost','forward','left','up','rollRight']) s.release(key)
          s.press('back')
        }
      }
    }
    s.tick()
    const dt = performance.now() - t
    times.push(dt)
    if(first === null && (mode==='stop' ? p.selections.at(-1)?.choice.task==='brake' :
        mode==='chord' ? p.velocity.length()>1e-5 :
        p.w.length() >= Math.PI/360)) {
      first = {tick:i+1, simulated_s:(i+1)/120, compute_ms:times.reduce((a,b)=>a+b,0)}
    }
  }
  if (s.frames-start !== n || s.testDone) throw Error('Incomplete interval')
  return {mode, pilots:s.flights.length+s.shadows.length, first, tick_ms:times}
}
"""


# This second clock includes the rendering loop. Never feed these
# measurements back into a trial's loss or simulated completion time.
LIVE = """
axis=>new Promise((resolve,reject)=>{
  const f=flightTest, s=f.s
  document.querySelector('#turnAxis').value='custom'
  for(const [j, k] of ['X','Y','Z'].entries())
    document.querySelector('#trial'+k).value=String(axis[j])
  document.querySelector('#trialArc').value='75'
  document.querySelector('#trialWindow').value='60'
  const events=[]
  const begin=performance.now()
  let last=begin
  const observe=()=>{
    const t=performance.now()
    if(t-begin>30000 || !s.trial || !f.run){reject(Error('timing run interrupted'));return}
    events.push([s.frames,t-begin,t-last])
    last=t
    if (s.frames<240){requestAnimationFrame(observe);return}
    f.stop()
    resolve({events,ticks:s.frames, wall_ms:t-begin,axis:s.axis,angle:s.degrees})
  }
  document.querySelector('#trial').click()
  requestAnimationFrame(observe)
})
"""


def stats(values):
    ordered = sorted(values)

    def quantile(p):
        return ordered[ceil(len(ordered) * p) - 1]

    return dict(
        ticks=len(values),
        mean_ms=mean(values),
        p50_ms=quantile(0.50),
        p95_ms=quantile(0.95),
        p99_ms=quantile(0.99),
        max_ms=max(values),
        over_tick=sum(t > 1000 / 120 for t in values),
    )


def measure(browser, file, repeats, axis, live):
    page = browser.new_page(viewport={"width": 1280, "height": 800})
    errors = []
    page.on("pageerror", lambda exc: errors.append(str(exc)))
    page.goto(file.resolve().as_uri())
    start(page, False)
    results = []
    frames = []
    for key in FLEET:
        page.evaluate("key => flightTest.load(key)", key)
        for sample in range(repeats + 1):
            for case in CASES:
                row = page.evaluate(RUN, [case, axis])
                assert row["pilots"] == (4 if case in ("grid", "off_axis") else 2)
                results.append(dict(vehicle=key, iteration=sample, **row))
        for rep in range(live):
            outcome = page.evaluate(LIVE, axis)
            assert outcome["axis"] == axis and outcome["angle"] == 75
            frames.append(dict(vehicle=key, iteration=rep, **outcome))
        print(key, len(results), flush=True)
    assert not errors, errors
    summary = {}
    for mode in CASES:
        values = [
            v
            for trial in results
            if trial["iteration"] and trial["mode"] == mode
            for v in trial["tick_ms"]
        ]
        assert len(values) == len(FLEET) * repeats * 720
        summary[mode] = stats(values)
    return dict(
        html_sha256=sha(file),
        browser=browser.version,
        units="wall milliseconds per 1/120 s simulation tick, rendering excluded",
        axis=axis,
        repeats=repeats,
        warmup_iterations=1,
        summary=summary,
        results=results,
        live_frames=frames,
    )


def compact(raw, output):
    """Retain both clocks and overrun denominators without embedding the preview."""
    data = json.loads(raw.read_bytes())
    head = {k: v for k, v in data.items() if k not in ("results", "live_frames")}
    frame_counts = [
        dict(vehicle=x["vehicle"], ticks=x["ticks"], wall_ms=x["wall_ms"], frames=len(x["events"]))
        for x in data["live_frames"]
    ]
    for mode in CASES:
        group = [r for r in data["results"] if r["mode"] == mode and r["iteration"] > 0]
        assert len(group) == len(FLEET) * data["repeats"]
        ticks = [t for r in group for t in r["tick_ms"]]
        assert len(ticks) == len(group) * 720 and stats(ticks) == data["summary"][mode]
        head["summary"][mode]["pilots"] = group[0]["pilots"]
    head.update(raw_sha256=sha(raw), live_frames=frame_counts)
    output.write_text(json.dumps(head, indent=2, allow_nan=False) + "\n")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("preview", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--repeats", type=int, default=3)
    cli.add_argument("--live", type=int, default=1)
    cli.add_argument("--summary", type=Path)
    args = cli.parse_args()
    assert args.repeats > 0 and not args.out.exists()
    with sync_playwright() as pw:
        browser = camera(pw)
        try:
            data = measure(browser, args.preview, args.repeats, [0.62, -0.7, 0.23], args.live)
        finally:
            browser.close()
    args.out.write_text(json.dumps(data, separators=(",", ":")) + "\n")
    if args.summary:
        compact(args.out, args.summary)
    print(json.dumps(data["summary"], indent=1))


if __name__ == "__main__":
    main()
