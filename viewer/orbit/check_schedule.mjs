// The time available for planning between browser paints must not
// change a valve command, arm an obsolete solution or alter the score.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { Sortie } from './mission.js'

const [file, out] = process.argv.slice(2)
const fleet = JSON.parse(readFileSync(file)).vehicles
const axis = [0.62, -0.7, 0.23]
const rows = []
const run = (src, interrupt) => {
  const a = new Sortie(src),
    b = new Sortie(src)
  const ticks = interrupt ? 240 : 1200
  const intervene = interrupt === 'pure' ? 4 : interrupt === 'target' ? 2 : 6
  let waiting = 0
  for (const s of [a, b]) s.reset(true, false, axis, 75, 60)
  // Force the synchronous reference to solve every candidate afresh.
  for (const p of [...a.flights, ...a.shadows.map((x) => x.other)]) p.firstTarget = null
  for (let i = 0; i < ticks; i++) {
    if (b.pilot.pulse?.plan) {
      waiting++
      assert(!b.prepare(-Infinity))
    }
    assert(b.prepare(Infinity))
    // At this point no physics step or telemetry write may have happened.
    assert.equal(b.frames, i)
    if (interrupt && i === intervene) {
      assert.deepEqual(a.report(), b.report())
      for (const s of [a, b]) {
        if (interrupt === 'limits') s.setTurnLimits(0, 0)
        if (interrupt === 'bias') s.setBias([0, 0, 100, 0])
        if (interrupt === 'target') s.gaze(-0.12, 0.09)
        if (interrupt === 'pure') s.press('pure')
        if (interrupt === 'motion') {
          s.press('boost')
          s.press('forward')
          s.press('left')
          s.press('rollRight')
        }
      }
    }
    a.tick()
    b.tick()
  }
  if (interrupt) {
    assert(waiting > 0)
    if (interrupt === 'limits' || interrupt === 'bias') {
      assert(b.trial && b.pilot.impulse === 0)
    } else assert(!b.trial)
    if (interrupt === 'pure') assert(b.pure && b.pilot.impulse === 0)
  }
  assert.deepEqual(a.report(), b.report())
  rows.push({ vehicle: src.name, interrupt, ticks, waiting })
}
for (const src of Object.values(fleet)) run(src, null)
for (const mode of ['pure', 'motion', 'target', 'limits', 'bias']) run(fleet.zaku, mode)
console.log(rows)
writeFileSync(out, JSON.stringify({ axis, angle: 75, rows }) + '\n')
