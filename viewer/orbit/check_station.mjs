// Deterministic position-hold trials with the equipped collaborative
// branch, true measured ports and normal 120 Hz collision checks.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import { dt, rad } from './mechanics.js'
import { Sortie } from './mission.js'
import { demonstrate, markerTick } from './tutorial.js'

const [path, key, output] = process.argv.slice(2)
const src = JSON.parse(readFileSync(path, 'utf8')).vehicles[key]
const tests = ['short', 'cross', 'demo', 'lateral', 'slow', 'rolling']
const time = 150,
  ticks = Math.round(time / dt)
const results = { vehicle: key, urdf: src.urdfHash, dt_s: dt, ticks, tests: [] }

function start(task) {
  const s = new Sortie(src)
  const drive = (action, ticks) => {
    s.press(action)
    for (let i = 0; i < ticks; i++) s.tick()
    s.release(action)
  }
  switch (task) {
    case 'short':
      drive('forward', 390)
      break
    case 'cross':
      s.pilot.velocity.set(2, 0.8, 0.3)
      break
    case 'demo':
      // Step the demonstration to the frame before it requests C.
      while (s.frames < markerTick(s)) demonstrate(s)
      break
    case 'lateral':
      s.press('boost')
      drive('left', 510)
      s.release('boost')
      break
    case 'slow':
      s.pilot.velocity.set(-0.15, 0.04, 0.07)
      break
    case 'rolling':
      drive('rollRight', 250)
      break
    default:
      throw Error('Unknown input')
  }
  assert(!s.position)
  s.press('park')
  s.release('park')
  return s
}

for (const task of tests) {
  const s = start(task),
    p = s.pilot
  const command = { position: s.position, target: s.target, local: new Vector3() }
  const before = p.impulse,
    initial = p.velocity.toArray()
  const inside = p.xyz.distanceTo(s.position) <= 0.25 && p.velocity.length() <= 0.05
  let peak = 0,
    peakRate = 0,
    first = inside ? 0 : null,
    since = first
  const samples = []
  for (let tick = 1; tick <= ticks; tick++) {
    p.step(command)
    const distance = p.xyz.distanceTo(s.position),
      speed = p.velocity.length(),
      rate = p.w.length() / rad
    peak = Math.max(peak, distance)
    peakRate = Math.max(peakRate, rate)
    assert(Number.isFinite(peak + peakRate + speed + p.impulse))
    if (distance <= 0.25 && speed <= 0.05) {
      first ??= tick
      since ??= tick
    } else since = null
    if (tick % 600 === 0) samples.push([tick * dt, distance, speed, rate])
  }
  const ok = since !== null && (ticks - since) * dt >= 10
  assert.equal(ok, p.station.held)
  const row = {
    task,
    initial_m_s: initial,
    peak_m: peak,
    peak_deg_s: peakRate,
    initially_within: inside,
    first_s: first ? first * dt : null,
    accepted: ok,
    stayed_within: ok && since === 0,
    entry_s: ok && since > 0 ? since * dt : null,
    confirmed_s: ok ? since * dt + 10 : null,
    power_violations: p.power.violations,
    impulse_Ns: p.impulse - before,
    last_m: p.xyz.distanceTo(s.position),
    last_m_s: p.velocity.length(),
    last_deg_s: p.w.length() / rad,
    trace_s_m_mps_dps: samples,
  }
  results.tests.push(row)
  console.log(
    key,
    task,
    ok,
    row.stayed_within ? 'already in range' : row.entry_s,
    row.last_m.toFixed(4),
    row.last_m_s.toFixed(5),
    row.last_deg_s.toFixed(2),
  )
}
writeFileSync(output, JSON.stringify(results, null, 2) + '\n')
const count = results.tests.filter((r) => r.accepted && r.power_violations === 0).length
console.log(key, 'confirmed', count, '/', results.tests.length)
assert.equal(count, results.tests.length)
