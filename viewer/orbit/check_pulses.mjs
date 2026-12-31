// Integrate every retained pulse and pure alternative. The input supplies
// only an actuator trajectory. All power, geometry, momentum and valve
// accounting still go through the production pilot and its interlocks.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import { Attitude } from './rotation.js'
import { Pilot } from './pilot.js'
import { dt, rad } from './mechanics.js'
import { Pulse } from './pulse.js'
import { EquipmentSweep } from './interference.js'
import { finiteHorizon, freeHorizon } from './deviation.js'
import { TurnMeasure } from './metrics.js'
import { record } from './check_exchange.mjs'
import library from './pulses.json' with { type: 'json' }

export function validate(src, g, pace = 1, folder, timed = null) {
  const p = new Pilot(src)
  const target = new Attitude().setFromAxisAngle(new Vector3(...g.axis), g.angle * rad)
  const ticks = Math.ceil(g.ticks / pace)
  const horizon = g.window || finiteHorizon
  const control = { local: new Vector3(), target, track: true, continuous: horizon === freeHorizon }
  if (!g.impulse) p.setPure(true)
  const current = new Pulse({ ...g, ticks, timed })
  const measure = new TurnMeasure(p, target, { calibrate: true })
  p.pulse = { target, current, fast: false }
  const geometry = folder ? [record(p)] : null
  const sweep = new EquipmentSweep(p.manifold.clearance)
  let interference = null
  let rate = 0,
    acc = 0,
    stop = 0,
    spin = 0,
    overlap = 0
  for (let i = 0; i < current.length; i++) {
    const before = p.dq.slice()
    p.step(control)
    measure.sample(p)
    interference ||= sweep.contact(p.chain)
    assert.equal(current.tick, i + 1)
    for (const [j, x] of p.dq.entries()) {
      rate = Math.max(rate, Math.abs(x) / p.power.maxRate[j])
      acc = Math.max(acc, Math.abs(x - before[j]) / (dt * p.power.maxAccel[j]))
      stop = Math.max(stop, src.bounds[0][j] - p.q[j], p.q[j] - src.bounds[1][j])
    }
    if (p.manifold.total > 1 && p.dq.some((x) => Math.abs(x) > 1e-5)) overlap++
    spin = Math.max(spin, p.w.length() / rad)
    if (geometry) geometry.push(record(p))
  }
  assert.equal(p.counter, current.length)
  if (geometry)
    writeFileSync(join(folder, src.name + '-pulse.' + g.sample + '.json'), JSON.stringify(geometry))
  const t = p.time
  const error = p.turnError / rad,
    w = p.w.length() / rad
  const d = p.deviation.read()
  const predicted = g.impulse / t
  const power = Math.max(
    p.power.peak / src.motors.combined_W,
    p.power.jointPeak / src.motors.joint_W,
  )
  const ok =
    measure.first > 0 &&
    // This check also measures slower tempos for longer tasks. The
    // selected window is enforced on both the action and its tail at use.
    error + Math.max(0.5, horizon - t) * w < 0.45 &&
    Math.abs(p.impulse - predicted) < 0.0001 &&
    rate <= 1 + 1e-8 &&
    acc <= 1 + 1e-8 &&
    power <= 1 + 1e-8 &&
    stop < 1e-8 &&
    p.power.violations === 0 &&
    p.power.reserveFaults === 0 &&
    !p.manifold.occluded &&
    !interference &&
    d.within_limits &&
    d.limited_ticks === 0 &&
    p.xyz
      .clone()
      .addScaledVector(p.velocity, Math.max(0.5, horizon - t))
      .length() <=
      0.5 + 1e-8
  return {
    sample: g.sample,
    pace,
    seconds: t,
    entry_s: measure.first ? measure.first * dt : null,
    price: measure.price(p.power.positiveJ),
    excess_deg: measure.off,
    ok,
    rate,
    acc,
    power,
    reserve_faults: p.power.reserveFaults,
    stop,
    error,
    w,
    spin,
    overlap_s: overlap * dt,
    predicted,
    actual: p.impulse,
    work: p.power.positiveJ,
    limited: d.limited_ticks,
    occluded: p.manifold.occluded,
    interference,
    window: horizon,
    fits_window: t + 0.5 <= horizon,
    peak_m: d.peak_m,
    peak_m_s: d.peak_m_s,
    terminal_m_s: d.terminal_m_s,
  }
}
import { pathToFileURL } from 'node:url'
if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const [file, key, out] = process.argv.slice(2)
  const src = JSON.parse(readFileSync(file)).vehicles[key]
  assert.equal(library[key].urdf, src.urdfHash)
  const rows = []
  for (const g of library[key].poses)
    for (const pace of [1, 0.8, 0.6]) {
      const r = validate(src, g, pace)
      assert.deepEqual(g.price[pace], r.price)
      if (!r.ok) console.log('fail', JSON.stringify(r))
      rows.push(r)
    }
  writeFileSync(out, JSON.stringify(rows) + '\n')
  console.log(key, rows.filter((r) => r.ok).length, '/', rows.length)
  assert(rows.every((r) => r.ok))
}
