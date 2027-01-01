// Held-out inertial state, real key mapping, and the installed actuator
// checks. Timing includes the first pilot tick, not loading the model.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import { Sortie, turnAxes } from './mission.js'
import { Burn } from './burn.js'
import { dt } from './mechanics.js'
import { actionKey } from './actions.js'
import bank from './actions.json' with { type: 'json' }

const [input, name, output] = process.argv.slice(2)
const src = JSON.parse(readFileSync(input)).vehicles[name]
const actions = bank.vehicles[name].actions
const report = []
const keys = [
  ['back', 'forward'],
  ['right', 'left'],
  ['down', 'up'],
]
function setup(axis, boost, learned) {
  const s = new Sortie(src)
  const p = s.pilot
  s.flights.length = 1
  if (!learned) p.actionBook = null
  p.velocity.set(-7, 5, 2.5)
  p.R.setFromAxisAngle(new Vector3(1, 2, -1).normalize(), 0.83)
  s.camera.copy(p.R)
  s.target.copy(p.R)
  axis.forEach((x, i) => {
    if (x) s.press(keys[i][+(x > 0)])
  })
  if (boost) s.press('boost')
  return s
}
function first(s) {
  const t = performance.now()
  s.tick()
  return performance.now() - t
}
for (const axis of turnAxes)
  for (const boost of [false, true]) {
    const local = new Vector3(...axis).normalize()
    const key = actionKey(local, boost),
      a = actions[key]
    const s = setup(axis, boost, true),
      p = s.pilot
    const baseline = setup(axis, boost, false)
    const aim = local.clone().applyQuaternion(p.R)
    const initial = p.velocity.clone()
    const liveMs = first(baseline)
    const rank = Burn.prototype.rank,
      adapt = Burn.prototype.adapt
    if (a)
      Burn.prototype.rank = Burn.prototype.adapt = () => assert.fail('unexpected search ' + key)
    const firstMs = first(s)
    Burn.prototype.rank = rank
    Burn.prototype.adapt = adapt
    const hit = p.burn?.decision?.retrieved
    assert.equal(hit, a ? key : undefined)
    if (!a) {
      report.push({ key, task: 'miss' })
      continue
    }
    assert(p.wanted.distanceTo(aim) < 1e-8)
    assert(!p.burn.selection && !p.burn.fit && p.burn.available)
    // At 12 s the boost can be rearming. Require a measured steady
    // interval and a positive tail, including any actual throttle change.
    let stable = null
    for (let j = 1; j < 12 / dt; j++) {
      s.tick()
      if (!stable && j >= 6 / dt - 1 && p.burn?.ready && p.response.read().final_axial_m_s2 > 0)
        stable = p.response.read()
    }
    const r = p.response.read()
    const dv = p.velocity.clone().sub(initial)
    const along = dv.dot(aim),
      off = dv.cross(aim).length() / along
    const acceleration = p.force.clone().applyQuaternion(s.camera.clone().invert())
    const angle = acceleration.angleTo(new Vector3(...a.measured[0].vector))
    const passed =
      along > 0 &&
      r.onset_s > 0 &&
      stable?.t90_s > 0 &&
      Math.min(...p.response.segment.series.slice(-Math.round(0.25 / dt))) >= 0.005 &&
      r.last_spin_deg_s < 0.2 &&
      off <= (a.task === 'requested' ? 0.2 : 2) &&
      (a.task === 'requested'
        ? Math.tan(acceleration.angleTo(local)) <= 0.2 && acceleration.dot(local) > 0
        : angle < 1e-5) &&
      p.power.violations === 0 &&
      p.power.reserveFaults === 0 &&
      p.manifold.peakFraction <= (boost ? 3 : 1) + 1e-8
    report.push({
      key,
      task: a.task,
      passed,
      firstMs,
      liveMs,
      along,
      off,
      angle,
      spin: r.last_spin_deg_s,
      peak: p.manifold.peakFraction,
      onset: r.onset_s,
      t90: stable?.t90_s,
      axial: r.final_axial_m_s2,
    })
  }
const direction = [1, 0, 0]
for (const change of [
  (s) => s.setTolerance(0.05),
  (s) => s.setBias([80, 10, 5, 5]),
  (s) => (s.src.mass += 100),
  (s) => (s.src.absentLinks = ['absent']),
  (s) => (s.src.loads = [{ index: 0, x: [0, 0, 0], radius: 0.1 }]),
  (s) => (s.pilot.H.z += 1),
  (s) => (s.pilot.q[0] += 0.001),
  (s) => s.gaze(0.1, 0.02),
  (s) => s.press('pure'),
  ...(src.equipment ? [(s) => s.press('weapon')] : []),
]) {
  const s = setup(direction, false, true)
  change(s)
  s.tick()
  assert(!s.pilot.burn?.decision?.retrieved, String(change))
}
const s = setup(direction, true, true)
s.pilot.manifold.burst.cooling = true
s.pilot.manifold.burst.left = 0
for (let j = 0; j < 6 / dt; j++) s.tick()
assert(s.pilot.manifold.peakFraction <= 1 + 1e-8)
writeFileSync(output, JSON.stringify(report))
const failed = report.filter((r) => r.passed === false)
console.log(
  name,
  report.length,
  report.filter((r) => r.passed).length,
  'verified',
  failed.length,
  'failed',
)
assert.deepEqual(failed, [])
