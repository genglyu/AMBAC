// Export the actual equipped 120 Hz geometry for an independent FCL check.
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import assert from 'node:assert/strict'
import { Vector3 } from 'three'
import { Attitude } from './rotation.js'
import { record } from './check_exchange.mjs'
import { EquipmentSweep } from './interference.js'
import examples from './contact_samples.json' with { type: 'json' }
import { Sortie } from './mission.js'
import { Pilot } from './pilot.js'
import { profile } from './loss.js'
import { pathLimits } from './power.js'
import { Equipped } from './equipment.js'
import { rad } from './mechanics.js'
import pulses from './pulses.json' with { type: 'json' }
import { validate } from './check_pulses.mjs'
import library from './recipes.json' with { type: 'json' }
import barrels from './barrels.json' with { type: 'json' }

const [input, key, folder] = process.argv.slice(2)
const src = JSON.parse(readFileSync(input)).vehicles[key]
const write = (label, frames) =>
  writeFileSync(join(folder, key + '-' + label + '.json'), JSON.stringify(frames))
const norm = (a) => Math.max(...a.map(Math.abs))
mkdirSync(folder, { recursive: true })
// Frozen counterexamples include both sides of entry and exit. Do not
// put rejected actions in the actual maneuver library for testing.
if (key === 'rx78') {
  assert.equal(examples.urdf, src.urdfHash)
  const p = new Pilot(src)
  const geometry = new EquipmentSweep(p.manifold.clearance)
  const frames = []
  for (const sample of examples.samples) {
    p.q = sample.q.slice()
    p.chain.pose(p.q)
    assert.equal(geometry.contact(p.chain), sample.pair, sample.candidate + ' frame ' + sample.tick)
    frames.push(record(p))
  }
  writeFileSync(join(folder, 'contacts.json'), JSON.stringify(frames))
}
for (const g of pulses[key].poses) {
  const result = validate(src, g, 1, folder)
  assert(result.ok, g.sample + ' ' + result.interference)
}
for (const pose of [...Object.values(library[key].poses).flat(), ...barrels[key].poses]) {
  const p = new Pilot(src)
  p.setPure(true)
  const c = new Equipped(src)
  const frames = [record(p)]
  for (const q of pose.path) {
    p.strokes.limits = profile(pathLimits(src, c, p.q, q), pose.pace ?? 1)
    p.strokes.next = () => q
    while (norm(p.q.map((x, j) => x - q[j])) > 1e-9 || norm(p.dq) > 1e-7) {
      p.step({ target: new Attitude(), local: new Vector3() })
      assert(p.time < 18)
      frames.push(record(p))
    }
  }
  assert.equal(p.power.violations, 0)
  write(pose.sample, frames)
}
const signs = [-1, 0, 1]
for (const i of signs)
  for (const j of signs)
    for (const k of signs) {
      if (!(i || j || k)) continue
      const p = new Pilot(src),
        frames = [record(p)]
      p.setPure(true)
      const target = new Attitude().setFromAxisAngle(new Vector3(i, j, k).normalize(), 30 * rad)
      let held = 0
      for (let tick = 0; tick < 2160; tick++) {
        p.step({ target, local: new Vector3() })
        frames.push(record(p))
        held = p.turnError < 0.1 * rad && p.w.length() < 0.1 * rad ? held + 1 : 0
        if (held >= 60) break
      }
      write('turn.' + [i, j, k].join('.'), frames)
    }

for (const side of [-1, 1]) {
  const p = new Pilot(src),
    target = new Attitude(),
    frames = [record(p)]
  const local = new Vector3()
  for (let tick = 0; tick < 120 * 24; tick++) {
    const roll = tick < 120 * 8 ? side : 0
    if (roll)
      target.copy(p.R).multiply(new Attitude().setFromAxisAngle(new Vector3(1, 0, 0), roll * 0.5))
    p.step({ target, local, roll, track: false, stabilize: tick >= 120 * 9 })
    frames.push(record(p))
    if (tick > 120 * 10 && p.standard && !p.returning) break
  }
  assert.equal(p.power.violations, 0)
  write('roll.' + side, frames)
}

for (const boost of [false, true])
  for (const side of ['rollLeft', 'rollRight']) {
    for (const interrupt of ['stabilize', 'back', 'weapon', 'pure']) {
      const s = new Sortie(src)
      const p = s.pilot,
        frames = [record(p)]
      s.press('forward')
      s.press(side)
      if (boost) s.press('boost')
      for (let i = 0; i < 120 * 16; i++) {
        if (i === 120 * (interrupt === 'pure' ? 1 : 6)) {
          s.release(side)
          s.release('forward')
          s.press(interrupt)
        }
        s.tick()
        frames.push(record(p))
      }
      assert.equal(p.power.violations, 0)
      write([side, boost ? 'fast' : 'normal', interrupt].join('.'), frames)
    }
  }
