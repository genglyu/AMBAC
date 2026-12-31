// Independently integrate each variable-rate alternative in Pilot,
// checking the actual per-tick joint, mesh, momentum and power limits.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import library from './pulses.json' with { type: 'json' }
import { retime, schedule } from './tempo.js'
import { dt, rad } from './mechanics.js'
import { Attitude } from './rotation.js'
import { Predictor } from './pulse_model.js'
import { validate } from './check_pulses.mjs'

const [file, key, out] = process.argv.slice(2)
const src = JSON.parse(readFileSync(file)).vehicles[key]
assert.equal(library[key].urdf, src.urdfHash)
// An online refit shares the trajectory before each perturbed knot.
// Compare every derivative with independent full-length differences,
// including forces, final spin and (when enabled) terminal velocity.
const solver = new Predictor(src)
for (const powered of [false, true]) {
  const item = library[key].poses.find((x) => !!x.impulse === powered)
  if (!item) continue
  const flow = structuredClone(item.flow)
  if (powered) flow.trimVelocity = true
  const goal = new Attitude().setFromAxisAngle(new Vector3(...item.axis), item.angle * rad)
  const ref = solver.trace(flow, 3, goal)
  const batches = solver.columns(flow, goal)
  let result
  do result = batches.next()
  while (!result.done)
  assert(result.value.some((c) => c.begin > 0))
  for (const { v, j, scale, d } of result.value) {
    const old = v[j]
    v[j] = old + 1e-5 * scale
    const shifted = solver.trace(flow, 3, goal)
    v[j] = old
    assert.deepEqual(
      d,
      shifted.map((x, i) => (x - ref[i]) / 1e-5),
      item.sample,
    )
  }
}
const rows = []
for (const item of library[key].poses) {
  const plan = retime(src, item.flow)
  let step
  do step = plan.next()
  while (!step.done)
  if (item.impulse) {
    assert.equal(step.value, null)
    continue
  }
  assert(step.value, item.sample)
  for (const pace of [1, 0.8, 0.6]) {
    const timed = schedule(step.value, pace)
    const result = validate(src, item, pace, undefined, timed)
    const uniform = Math.ceil(item.ticks / pace) * item.flow.points.length * dt
    if (!result.ok) console.error(key, JSON.stringify(result))
    rows.push({ ...result, uniform, estimated_work: timed.positive })
  }
}
writeFileSync(out, JSON.stringify(rows) + '\n')
console.log(key, rows.filter((x) => x.ok).length, '/', rows.length)
assert(rows.length && rows.every((x) => x.ok && x.actual === 0 && x.w < 1e-8))
