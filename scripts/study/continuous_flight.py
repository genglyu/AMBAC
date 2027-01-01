"""Compare renderer cadence and executed physics in an instrumented offline build."""

import argparse
import json
import subprocess
from itertools import pairwise
from pathlib import Path

import numpy as np
from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera
from viewer.orbit.check_browser import start
from viewer.orbit.qualify import FLEET, HERE, sha

RUN = """([mode,dur])=>{
const f=flightTest,s=f.s
s.reset()
const p=s.pilot, a=s.prepare.bind(s), t=s.tick.bind(s), orig=f.view.draw.bind(f.view)
let cost=0, setup=0, n=0, lost=0, pressed=false
const history=[],marks=[],samples=[]
s.prepare=function(...args){
 const tm=performance.now(),ok=a(...args)
 if(!ok)lost++
 setup+=performance.now()-tm
 return ok
}
s.tick=function(...args){
 const i=s.frames
 if(!pressed){
  if(['forward','wfast','wlook'].includes(mode))s.press('forward')
  if(['wfast'].includes(mode))s.press('boost')
  pressed=true
 }
 if(['look','wfast','wlook'].includes(mode)&&i%2===0)
    s.lookInput(.0025+Math.sin(i/96)*.0017,.0035*Math.cos(i/140))
 const start=performance.now()
 const x=t(...args)
 const elapsed=performance.now()-start
 cost+=elapsed;n++;samples.push(elapsed)
 const ph=p.burn?.phase||p.pair?.phase||'other'
 if(marks.at(-1)?.[1]!==ph)marks.push([i,ph])
 return x
}
return new Promise((resolve,reject)=>{
 let now=0,tm=0,done=false
 f.view.draw=function(...args){
  const t0=performance.now(),r=orig(...args),end=performance.now()
  if(!tm){tm=t0;now=t0}
  const dt=t0-now
  history.push([s.frames,n,dt,cost,setup,end-t0,lost,p.velocity.length(),p.w.length(),p.manifold.total])
  cost=0;setup=0;n=0;lost=0;now=t0
  if((s.frames>=dur*120||end-tm>dur*1700)&&!done){
    done=true
    f.view.draw=orig;s.prepare=a;s.tick=t
    const row={elapsed_ms:t0-tm,frames:s.frames,age:s.seconds,history,samples,marks}
    f.stop()
    resolve(row)
  }
  return r
 }
 document.querySelector('#play').click()
 setTimeout(()=>reject(Error('animation timeout')),dur*2000+3000)
})
}"""


THRUST = """async (key)=>{
  const f=flightTest
  await f.load(key,false)
  const s=f.s
  s.reset()
  const p=s.pilot, samples=[]
  s.press("forward")
  for(let i=1;i<=20*120;++i){
    s.tick()
    if(i%120===0) samples.push(p.velocity.length())
  }
  return {speed_m_s:samples, violations:p.power.violations, faults:p.power.reserveFaults}
}"""


def startup(model, out):
    """Use one Node process per body, sequentially, to avoid concurrent timing workers."""
    rows = []
    for key in FLEET:
        path = out / f"startup-{key}.json"
        subprocess.run(["node", HERE / "check_actions.mjs", model, key, path], check=True)
        cases = json.loads(path.read_bytes())
        assert len(cases) == 52
        rows.extend(r for r in cases if r["task"] != "miss")
    assert all(r["passed"] for r in rows)
    return dict(
        node=subprocess.check_output(["node", "--version"], text=True).strip(),
        model_sha256=sha(model),
        actions_sha256=sha(HERE / "actions.json"),
        matched=len(rows),
        live_median_ms=float(np.median([r["liveMs"] for r in rows])),
        recall_median_ms=float(np.median([r["firstMs"] for r in rows])),
    )


def summarize(data):
    # The first ten draws include the transition out of the paused menu.
    h = np.asarray(data["history"])[10:]
    if not len(h) or data["frames"] < 12 * 120:
        raise RuntimeError("Incomplete 12 second flight")

    def stats(samples):
        return [float(v) for v in np.percentile(samples, [50, 95, 99, 100])]

    return dict(
        frames=len(h),
        ticks=data["frames"],
        elapsed_ms=data["elapsed_ms"],
        end_speed_m_s=h[-1, 7],
        frame_ms=stats(h[:, 2]),
        simulation_ms=stats(h[:, 3] + h[:, 4]),
        draw_ms=stats(h[:, 5]),
        tick_ms=stats(data["samples"]),
        no_tick=int(sum(h[:, 1] == 0)),
        slow_frames=int(sum(h[:, 2] > 25)),
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("preview", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--model", type=Path, help="Also time paired first ticks in Node")
    cli.add_argument("--timing", type=Path, help="Append to the corresponding check_latency summary")
    args = cli.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    errors = []
    with sync_playwright() as pw:
        browser = camera(pw)
        results = dict(
            preview=sha(args.preview),
            browser=browser.version,
            percentiles=[50, 95, 99, 100],
            cases={},
            sustained={},
        )
        try:
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.on("pageerror", lambda exc: errors.append(str(exc)))
            page.goto(args.preview.resolve().as_uri())
            start(page, False)
            for key in ("rx78", "zaku"):
                for mode in ("forward", "wlook", "wfast", "look"):
                    page.evaluate("k=>flightTest.load(k,false)", key)
                    page.wait_for_timeout(400)
                    case = key + "-" + mode
                    data = page.evaluate(RUN, [mode, 12])
                    (args.out / (case + ".json")).write_text(json.dumps(data))
                    row = summarize(data)
                    print(case, round(row["frame_ms"][2], 2), round(row["end_speed_m_s"], 3), flush=True)
                    results["cases"][case] = row
            for key in ("rx78", "zaku"):
                burn = page.evaluate(THRUST, key)
                speeds = burn["speed_m_s"]
                assert not burn["violations"] and not burn["faults"]
                assert len(speeds) == 20 and all(a < b for a, b in pairwise(speeds[5:]))
                results["sustained"][key] = burn
        finally:
            browser.close()
    if errors:
        raise RuntimeError(errors)
    if args.model:
        results["startup"] = startup(args.model, args.out)
    (args.out / "cadence.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")
    if args.timing:
        timing = json.loads(args.timing.read_bytes())
        assert (timing["html_sha256"], timing["browser"]) == (results["preview"], results["browser"])
        timing["cadence"] = results
        args.timing.write_text(json.dumps(timing, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
