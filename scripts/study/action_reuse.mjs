// Distinguish repeated thrust from direction changes. No reset, pose
// injection or velocity correction between the six segments of a flight.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import book from '../../viewer/orbit/actions.json' with { type: 'json' }
import { record } from '../../viewer/orbit/check_exchange.mjs'
import { Sortie } from '../../viewer/orbit/mission.js'
import { Burn } from '../../viewer/orbit/burn.js'
import { dt } from '../../viewer/orbit/mechanics.js'

const [model, out, folder] = process.argv.slice(2)
const fleet = JSON.parse(readFileSync(model)).vehicles
const commands = [
  ['start', ['forward'], [1, 0, 0]],
  ['repeat', ['forward'], [1, 0, 0]],
  ['diagonal', ['forward', 'right'], [1, -1, 0]],
  ['right', ['right'], [0, -1, 0]],
  ['back', ['back'], [-1, 0, 0]],
  ['forward', ['forward'], [1, 0, 0]],
]
const rows = []
const solving = new WeakSet()
const adapt = Burn.prototype.adapt
Burn.prototype.adapt = function* (p, ...args) {
  solving.add(p)
  return yield* adapt.call(this, p, ...args)
}
for (const [key, src] of Object.entries(fleet)) {
  for (const fast of [false, true]) {
    for (const practice of ['online', 'starts', 'links']) {
      const s = new Sortie(src)
      const p = s.pilot
      const frames = folder && p.chain.kit ? [] : null
      if (practice === 'online') p.actionBook = null
      if (practice === 'starts') p.actionBook = { ...book.vehicles[key], links: null }
      function tick() {
        s.tick()
        const limits = p.calibration.motors.urdf_bounds_rad
        assert(p.q.every((q, j) => q >= limits[0][j] - 1e-8 && q <= limits[1][j] + 1e-8))
        if (frames) frames.push(record(p))
      }
      if (fast) s.press('boost')
      for (const [command, keys, axis] of commands) {
        const aim = new Vector3(...axis).normalize().applyQuaternion(s.camera)
        const initial = p.velocity.clone()
        const index = p.selections.length
        solving.delete(p)
        for (const name of keys) s.press(name)
        let fit = false
        for (let i = 0; i < Math.round(8 / dt); ++i) {
          tick()
          fit ||= Boolean(p.burn?.fit || p.burn?.turn || solving.has(p))
        }
        const dv = p.velocity.clone().sub(initial)
        const gain = dv.dot(aim)
        const lateral = dv.cross(aim).length()
        const first = p.selections.slice(index).find((r) => r.choice.task === 'translate')
        assert(Number.isFinite(gain + lateral))
        assert.equal(p.power.violations, 0)
        assert.equal(p.power.reserveFaults, 0)
        const source = first?.motion_source ?? null
        if (practice === 'online') assert(!['practiced', 'projected'].includes(source))
        if (first?.choice.handoff) assert(practice === 'links' && first.choice.retrieved)
        rows.push({
          key,
          fast,
          practice,
          command,
          source,
          fit,
          gain,
          lateral,
          onset_s: p.response.read()?.onset_s ?? null,
          handoff: !!first?.choice.handoff,
          retrieved: first?.choice.retrieved ?? null,
          within: gain > 0 && lateral <= 0.2 * gain,
        })
        for (const name of keys) s.release(name)
        if (command !== 'forward') for (let i = 0; i < Math.round(0.25 / dt); ++i) tick()
      }
      if (frames)
        writeFileSync(
          join(folder, [key, practice, +fast].join('-') + '.json'),
          JSON.stringify(frames),
        )
    }
  }
}
assert.equal(rows.length, 180)
writeFileSync(out, JSON.stringify(rows, null, 2) + '\n', { flag: 'wx' })
for (const practice of ['online', 'starts', 'links']) {
  for (const [command] of commands) {
    const group = rows.filter((r) => r.practice === practice && r.command === command)
    const count = (fn) => group.filter(fn).length
    console.log(
      practice,
      command,
      group.length,
      count((r) => ['practiced', 'projected'].includes(r.source)),
      count((r) => r.source === 'revalidated'),
      count((r) => r.fit),
      count((r) => r.gain > 0),
      count((r) => r.within),
    )
  }
}
