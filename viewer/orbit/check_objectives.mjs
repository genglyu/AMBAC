// Independent paired trials. Compare actual actuators at 120 Hz and
// cross-check the independently measured flights, including the braking tail.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { Sortie, turnAxes } from './mission.js'
import { Attitude } from './rotation.js'
import { TurnMeasure } from './metrics.js'
import { defaultBias, normalizeBias } from './loss.js'
import { dt, rad } from './mechanics.js'

const [folder, key, output] = process.argv.slice(2)
const read = (...args) => JSON.parse(readFileSync(join(folder, ...args)))
const src = read('installed.json').vehicles[key]
const fuel = [0, 0, 0, 100]
const drift = new Vector3(7.5, -3, 2.25)
const trials = [],
  translations = []
const max = (v, a) => Math.max(v, Math.abs(a))
function gap(p, b) {
  // Position and linear velocity are compared in their inertial frames below.
  let force = 0,
    servo = 0,
    joint = 0
  for (let j = 0; j < p.q.length; j++) joint = max(joint, p.dq[j] - b.dq[j])
  for (const [j, t] of p.manifold.ports.entries()) {
    force = max(force, t.force - b.manifold.ports[j].force)
    servo = Math.max(servo, t.servo.distanceTo(b.manifold.ports[j].servo))
  }
  return [joint, force, servo]
}
function compare(a, b, shift, peaks) {
  const pos = b.xyz
    .clone()
    .sub(a.xyz)
    .addScaledVector(shift, -a.counter * dt)
  const vel = b.velocity.clone().sub(a.velocity).sub(shift)
  for (const [i, v] of [...gap(a, b), pos.length(), vel.length(), a.w.distanceTo(b.w)].entries())
    peaks[i] = Math.max(peaks[i] || 0, v)
}
const rest = new Vector3()
const tested = ['normal', 'fast'].map(
  (mode) => read('grid', key + '-mixed-' + mode + '.json').trials,
)
function run(weights, boost, axis, initial = rest) {
  const p = new Pilot({ ...src, weights: normalizeBias(weights) })
  p.velocity.copy(initial)
  const target = new Attitude().setFromAxisAngle(new Vector3(...axis).normalize(), 30 * rad)
  return {
    p,
    m: new TurnMeasure(p, target),
    cmd: { local: new Vector3(), target, track: true, turning: true, boost },
  }
}
for (const [id, axis] of turnAxes.entries()) {
  const cases = [
    run(defaultBias, false, axis),
    run(defaultBias, false, axis, drift),
    run(defaultBias, true, axis),
    run(fuel, true, axis),
  ]
  const inertial = [],
    fast = []
  for (let i = 0; i < 2160; i++) {
    for (const { p, m, cmd } of cases) {
      p.step(cmd)
      m.sample(p)
    }
    compare(cases[0].p, cases[1].p, drift, inertial)
    compare(cases[2].p, cases[3].p, rest, fast)
  }
  const rows = cases.map(({ p, m }) => ({
    ...m.read(p),
    positive_J: p.power.positiveJ,
    impulse_Ns: p.impulse,
  }))
  for (const [i, fold] of [
    [0, 0],
    [2, 1],
  ]) {
    const ref = tested[fold][id]
    assert.deepEqual(ref.axis, axis)
    for (const k of ['settled_s', 'positive_J', 'impulse_Ns', 'off_axis_deg'])
      assert.equal(rows[i][k], ref[k], JSON.stringify([key, axis, fold, k, rows[i][k], ref[k]]))
  }
  trials.push({
    axis,
    id,
    fast,
    inertial,
    arrival: rows.slice(0, 4).map((r) => r.settled_s),
  })
}
for (const keys of [
  ['forward'],
  ['back'],
  ['right'],
  ['left'],
  ['up'],
  ['down'],
  ['forward', 'rollLeft'],
  ['forward', 'up', 'left', 'rollRight'],
  ['back', 'rollRight'],
  ['left', 'down', 'rollLeft'],
]) {
  const pair = [defaultBias, fuel].map((weights) => new Sortie(src, false, 0.2, 0.5, 0.05, weights))
  const fast = []
  for (const s of pair) for (const k of ['boost', ...keys]) s.press(k)
  for (let i = 0; i < 720; i++) {
    for (const s of pair) s.tick()
    compare(pair[0].pilot, pair[1].pilot, rest, fast)
  }
  translations.push({ keys, fast })
}
const record = {
  vehicle: key,
  initial_m_s: drift.toArray(),
  columns: ['dq_rad_s', 'thrust_N', 'servo_rad', 'position_m', 'velocity_m_s', 'spin_rad_s'],
  trials,
  translations,
}
writeFileSync(output, JSON.stringify(record) + '\n')
for (const t of [...trials, ...translations])
  assert(
    t.fast.every((x) => x === 0),
    JSON.stringify(t),
  )
for (const t of trials) {
  assert(
    t.inertial.every((v, i) => (i === 3 || i === 4 ? v < 1e-8 : v === 0)),
    JSON.stringify(t),
  )
  assert(t.arrival.every((x) => x > 0))
  assert(t.arrival[0] === t.arrival[1] && t.arrival[2] === t.arrival[3])
}
console.log(key, trials.length, translations.length)
