// Measure out-of-library pure-limb estimates and the decisions that
// compete with them. Neither mixed pilot can read the pure rollout.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { TurnMeasure } from './metrics.js'
import { limbEstimate } from './pivot.js'
import { Attitude, logarithm } from './rotation.js'
import { rad, dt } from './mechanics.js'
import library from './pivots.json' with { type: 'json' }

const [model, shard, out] = process.argv.slice(2)
const src = JSON.parse(readFileSync(model)).vehicles.zeong
assert.equal(src.urdfHash, library.urdf)
const vector = (a) => new Vector3(...a).normalize()
// Preserve the former estimator for paired prediction errors.
function nearest(angle, u) {
  const samples = library.reference.filter((r) => r.mode === 'fast')
  const sample = samples.reduce((a, b) =>
    Math.abs(angle / rad - a.degrees) < Math.abs(angle / rad - b.degrees) ? a : b,
  )
  const merit = ([d]) => vector(d).dot(u)
  const which = sample.rows.reduce((a, b) => (merit(a) > merit(b) ? a : b))
  return which[1] * (angle / (rad * sample.degrees))
}
let exact = 0
for (const { mode, degrees, rows } of library.reference) {
  for (const [d, seconds, positive, angle] of rows) {
    const v = limbEstimate(degrees * rad, vector(d), mode === 'fast')
    for (const [key, ref] of Object.entries({ seconds, positive, angle }))
      assert(Math.abs(v[key] - ref) <= 1e-11 * Math.max(1, ref))
    // Cross a face, edge, or sign tie without changing the magnitude.
    const u = vector(d)
    for (const perturb of [-1e-10, 1e-10]) {
      const shifted = u
        .clone()
        .addScaledVector(new Vector3(2, -1, 3), perturb)
        .normalize()
      const probe = limbEstimate(degrees * rad, shifted, mode === 'fast')
      assert(Math.abs(probe.seconds - v.seconds) < 1e-6)
    }
    exact++
  }
}
assert.equal(exact, 208)
function flight(axis, degrees, boost, pure = false) {
  const p = new Pilot(src)
  if (pure) p.setPure(true)
  const target = new Attitude().setFromAxisAngle(axis, degrees * rad)
  const cmd = { target, local: new Vector3(), boost, track: true, turning: true, continuous: true }
  const meter = new TurnMeasure(p, target)
  for (let i = 0; i < 60 / dt; i++) {
    p.step(cmd)
    meter.sample(p)
  }
  const observed = meter.read(p)
  assert.equal(p.power.violations, 0)
  assert(observed.settled_s === null || observed.settled_s > 0)
  if (pure) assert.equal(p.impulse, 0)
  const entry = p.selections[0]
  if (!pure) {
    assert(entry && entry.time_s >= 0)
    const choice = entry.choice
    for (const c of entry.candidates) {
      assert(c.score >= choice.score - 1e-9)
      if (boost) assert.equal(c.score, c.duration_s)
    }
  }
  return {
    settled_s: observed.settled_s,
    default_loss: observed.cost?.score ?? null,
    task: entry?.choice.task ?? null,
    decision_s: entry?.time_s ?? null,
    forecast_s: entry?.choice.duration_s ?? null,
    overlap_s: observed.concurrent_s,
    positive_J: p.power.positiveJ,
    impulse_Ns: p.impulse,
  }
}
const trials = []
const seed = 23109157 + Number(shard)
let state = seed
const draw = () => (state = (Math.imul(1664525, state) + 1013904223) >>> 0) / 2 ** 32
for (let n = 0; n < 32; n++) {
  const z = draw() * 2 - 1,
    phi = draw() * 2 * Math.PI,
    r = Math.sqrt(1 - z * z)
  const axis = new Vector3(r * Math.cos(phi), r * Math.sin(phi), z).normalize()
  const degrees = [22.5, 45, 75, 15 + 75 * draw()][n % 4]
  const err = logarithm(new Attitude(), new Attitude().setFromAxisAngle(axis, rad * degrees))
  const angle = err.length(),
    u = err.normalize()
  const old = nearest(angle, u),
    estimate = limbEstimate(angle, u, true)
  const before = limbEstimate(angle - 1e-10, u, true)
  const after = limbEstimate(angle + 1e-10, u, true)
  assert(Math.abs(before.seconds - after.seconds) < 1e-6)
  const normal = flight(axis, degrees, false)
  const fast = flight(axis, degrees, true)
  const pure = flight(axis, degrees, true, true)
  trials.push({
    axis: axis.toArray(),
    degrees,
    nearest_s: old,
    interpolated_s: estimate.seconds,
    pure,
    normal,
    fast,
  })
}
writeFileSync(
  out,
  JSON.stringify({ vehicle: src.name, seed, dt_s: dt, window_s: 60, exact, trials }) + '\n',
)
console.log(seed, trials.length, exact)
