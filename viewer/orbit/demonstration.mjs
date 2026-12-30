// Generate a complete input log as well as a calibration-only take for the companion film.
import { readFile, writeFile } from 'node:fs/promises'
import assert from 'node:assert/strict'
import { Sortie, replay } from './sortie.js'
import { demonstrate, trainingTicks } from './demonstration.js'
import { rad } from './mechanics.js'

const [calibration, output, script] = process.argv.slice(2)
const { vehicles } = JSON.parse(await readFile(calibration, 'utf8'))
const model = vehicles.rx78
delete model.fixtures
const s = new Sortie(model)
const p = s.pilot
let held,
  peak = 0,
  retreat = false
while (s.frames < trainingTicks) {
  demonstrate(s)
  if (s.locked) {
    if (!held) held = s.target.clone()
    assert.deepEqual(held.toArray(), s.target.toArray())
  }
  if (s.position) {
    peak = Math.max(peak, p.xyz.distanceTo(s.position))
    retreat ||= p.velocity.x < -2
  }
  if (s.frames % 120 === 0)
    console.log(
      s.seconds,
      p.xyz.x.toFixed(2),
      p.velocity.x.toFixed(2),
      (p.w.length() / rad).toFixed(2),
      (p.turnError / rad).toFixed(2),
      s.gate,
    )
}
assert.ok(s.locked && s.position && s.gate === 1 && peak > 30 && retreat)
assert.ok(p.xyz.distanceTo(s.position) < 0.05 && p.velocity.length() < 0.1)
assert.ok(p.turnError < 0.5 * rad && p.w.length() < 0.5 * rad)
const log = JSON.parse(JSON.stringify(s.report()))
const copy = replay(model, log)
assert.deepEqual(JSON.parse(JSON.stringify(copy.report())), log)
await writeFile(output, JSON.stringify(log) + '\n')
await writeFile(
  script,
  JSON.stringify({
    model,
    frames: trainingTicks / 4,
    finish: log.finish,
    gates: log.gates,
    peak_m: peak,
  }) + '\n',
)
